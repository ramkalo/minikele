/**
 * The wavetable oscillator: a phase accumulator reading band-limited tables.
 *
 * Shape     — 0..4, continuous. Whole numbers are the pure shapes (OSC_SHAPE_LABELS); a fraction is a crossfade between
 *             its two neighbours, so the wave morphs Sine → Triangle → Saw → Square rather than switching. A blend of
 *             two band-limited tables is still band-limited. Past Square there is nothing to crossfade to: the square
 *             narrows toward PULSE_WIDTH, so the last stretch is one shape getting thinner.
 * Width     — the square's duty, 0.01..0.99 (0.5 is a true square).
 * Octave, Semitones, Cents, Pitch — the tuning from the played pitch (setPitch), summed. Octave and Semitones move in
 *             whole steps; Pitch is smooth over PITCH_RANGE semitones either way, so it can be swept.
 * Level     — the output gain, 0..1.
 * Phase reset — on, noteOn() starts every note from the same point, so attacks are consistent.
 *
 * Every whole shape has the same fundamental as the sine (wavetable.hpp), so the morph changes the harmonics and keeps
 * the bass. A narrower pulse has less fundamental, as it should.
 *
 * The pulse is two saw reads offset by the width and subtracted, which keeps it band-limited at any width and lets the
 * width be swept continuously. tick() takes a phase-modulation offset so the same oscillator serves as an FM operator
 * (FmOperators.hpp) without a separate code path.
 *
 * setParams() and setPitch() are block-rate; process() glides the frequency from the last block's to this one across
 * the block, and smooths the level.
 *
 * Phase in — process() takes an optional phase-modulation buffer, one offset in cycles per sample (cross mod:
 *             osc/CrossMod.hpp), each added to the phase the table is read at. While it is modulated the oscillator's frequency at any
 *             moment is its pitch plus how fast that signal moves, so the table is picked from the highest of that in
 *             the block: the oscillator's own harmonics stay under Nyquist. The sidebands a deep or high modulator
 *             adds are not limited (the sine has one table; nothing here oversamples).
 *
 * Sync — hard sync, one signal per sample: 0 is nothing, and a value v in (0, 1] says a cycle started v of a sample
 *        after this sample was read. predictSync() writes the cycles this oscillator will start in the block about to
 *        be processed, before process() runs, so oscillators that render earlier can follow it (the engine's ahead
 *        step: library/engine/README.md). process() takes another oscillator's as its sync input: at each v it starts
 *        its own cycle over at that moment, the jump band-limited by a two-sample polyBLEP (util/PolyBlep.hpp). A
 *        synced oscillator's own cycles start where its master's do, so its sync output follows its input.
 */
#pragma once

#include <cmath>
#include <limits>

#include "../util/PolyBlep.hpp"
#include "../util/math.hpp"
#include "wavetable.hpp"

namespace dsp {

namespace OscShape {
enum : int {
  Sin = 0,
  Tri = 1,
  Saw = 2,
  Square = 3,
  /** A narrow pulse: between Square and here the width narrows from the square's to PULSE_WIDTH. */
  Pulse = 4,
};
}
constexpr const char* OSC_SHAPE_LABELS[] = {"Sine", "Triangle", "Saw", "Square", "Pulse"};
/** The Pulse stop's width, as a fraction of the cycle; the square is 0.5. */
constexpr double PULSE_WIDTH = 0.125;
/** The saw table's ramp level: a saw whose fundamental is 1 (wavetable.hpp) ramps from π/2 down to −π/2. */
constexpr double SAW_LEVEL = PI / 2;
/** The triangle table's peak: a triangle whose fundamental is 1 reaches π²/8. */
constexpr double TRI_LEVEL = PI * PI / 8;
/** The pulse is half the difference of two saws, so a square's fundamental is 1, the sine's (two saws' would be 2). */
constexpr double PULSE_SCALE = 0.5;

/** When a note starts the phase over: never, every note, or only a note that starts a silent voice. */
enum class PhaseReset { Free = 0, Reset = 1, FromSilence = 2 };

/** Octave reaches two octaves either way (in whole octaves); semitones two octaves either way; cents half a semitone; pitch (in semitones, not rounded) four octaves either way. */
constexpr double OCTAVE_RANGE = 2;
constexpr double SEMITONE_RANGE = 24;
constexpr double CENTS_RANGE = 50;
constexpr double PITCH_RANGE = 48;

/** A frequency `semitones` above (or below) `hz`. */
inline double transpose(double hz, double semitones) noexcept { return hz * std::pow(2.0, semitones / 12); }

class WavetableOscillator {
 public:
  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    bank = &wavetableBank(sampleRate);
    level.prepare(sampleRate);
    reset();
  }

  void reset() noexcept {
    phase = 0;
    lastPm = 0;
    lastInc = std::numeric_limits<double>::quiet_NaN();
    level.reset(levelTarget);
    pendingBlep = 0;
  }

  /**
   * A note starts. Phase reset Reset starts every note from phase 0; From silence only a note that starts a silent voice
   * (`sounding` false: the amp envelope had finished), so a legato or retriggered note in a mono voice carries on
   * without a step; Free never resets. A reset starts from `startPhase` (cycles, 0..1; 0 unless a unison copy).
   */
  void noteOn(bool sounding = false, double startPhase = 0) noexcept {
    if (phaseReset == PhaseReset::Reset || (phaseReset == PhaseReset::FromSilence && !sounding)) setPhase(startPhase);
  }

  /** The played pitch in Hz (glide, bend and any pitch modulation included), each block. */
  void setPitch(double hz) noexcept { pitchHz = hz > 0 ? hz : 0; }

  /** shape 0..4, octave (whole octaves)/semitones/cents of tuning, width 0.01..0.99, level 0..1, phaseReset 0..2 (Free, Reset, From silence), pitch in semitones, not rounded. Block-rate. */
  void setParams(double shape, double octave = 0, double semitones = 0, double cents = 0, double width = 0.5,
                 double level = 1, double phaseReset = 2, double pitch = 0) noexcept {
    setShape(shape);
    tune = clamp(roundHalfUp(octave), -OCTAVE_RANGE, OCTAVE_RANGE) * 12 + clamp(roundHalfUp(semitones), -SEMITONE_RANGE, SEMITONE_RANGE)
        + clamp(cents, -CENTS_RANGE, CENTS_RANGE) * 0.01 + clamp(pitch, -PITCH_RANGE, PITCH_RANGE);
    this->width = clamp(width, 0.01, 0.99);
    levelTarget = clamp(level, 0, 1);
    this->phaseReset = static_cast<PhaseReset>(static_cast<int>(clamp(roundHalfUp(phaseReset), 0, 2)));
  }

  /** The frequency it plays now: the pitch with the tuning applied, at most half the sample rate (past it, it would fold back down). */
  double frequency() const noexcept {
    const double hz = transpose(pitchHz, tune), nyquist = sampleRate * 0.5;
    return hz < nyquist ? hz : nyquist;
  }

  /**
   * Writes n samples from offset (overwriting). `pm`, when given, is a phase-modulation buffer read from the same
   * offset: one phase offset in cycles per sample (cross mod, osc/CrossMod.hpp). Null is no modulation. `sync`, when
   * given, is a hard-sync signal read from the same offset (see Sync above). Null is no sync.
   */
  void process(float* out, int offset, int n, const float* pm = nullptr, const float* sync = nullptr) DSP_NONBLOCKING {
    const Glide glide = glideFor(n);
    // The first block after prepare() or reset() starts on its setting instead of gliding to it.
    if (std::isnan(lastInc)) level.reset(levelTarget);
    // The table is picked from the highest frequency the block plays: its pitch, plus how fast the phase signal moves.
    selectMip(((glide.from > glide.inc ? glide.from : glide.inc) + (pm ? sweep(pm, offset, n) : 0)) * sampleRate);
    double current = glide.from;
    for (int i = 0; i < n; i++) {
      current += glide.step;
      const double offsetNow = pm ? pm[offset + i] : 0;
      const double v = sync ? syncAt(sync[offset + i]) : 0;
      double y = shapeAt(phase + offsetNow, width) + pendingBlep;
      pendingBlep = 0;
      if (v > 0) {
        // The cycle starts over v of a sample from now: this sample and the next take the step's polyBLEP.
        const Smoothing smoothing = restart(phase + offsetNow, offsetNow, v, current);
        y += smoothing.now;
        pendingBlep = smoothing.next;
        phase = (1 - v) * current;
      } else {
        advance(phase, current);
      }
      out[offset + i] = static_cast<float>(y * level.step(levelTarget));
    }
    lastInc = glide.inc;
  }

  /**
   * Writes into `out`, from offset for n samples, the cycles process() will start in the same block (see Sync above),
   * changing nothing: it runs process()'s glide and accumulator on copies. `sync` is the sync input process() will
   * be given (null for none). Called before process() in the same block, after this block's pitch and params are set.
   */
  void predictSync(float* out, int offset, int n, const float* sync = nullptr) const noexcept {
    const Glide glide = glideFor(n);
    double p = phase, current = glide.from;
    for (int i = 0; i < n; i++) {
      current += glide.step;
      const double v = sync ? syncAt(sync[offset + i]) : 0;
      if (v > 0) {
        p = (1 - v) * current;
        out[offset + i] = static_cast<float>(v);
        continue;
      }
      const double before = p;
      out[offset + i] = advance(p, current) ? static_cast<float>(syncFraction(before, current)) : 0.0f;
    }
  }

  /** Start from phase 0 now. */
  void resetPhase() noexcept { phase = 0; }

  /** Start from phase p (cycles, wrapped into 0..1) now. */
  void setPhase(double p) noexcept { phase = p - std::floor(p); }

  /**
   * A whole shape, or a fraction between two (see above). Past Square there
   * is nothing to crossfade to: the square itself narrows toward the Pulse
   * stop's width, so the last stretch of the axis is one shape getting thinner.
   */
  void setShape(double shape) noexcept {
    if (!(shape > 0)) shape = 0;
    else if (shape > OscShape::Pulse) shape = OscShape::Pulse;
    if (shape >= OscShape::Square) {
      shapeA = OscShape::Square;
      shapeB = OscShape::Square;
      mix = 0;
      narrow = shape - OscShape::Square;
      return;
    }
    shapeA = static_cast<int>(std::floor(shape));
    shapeB = shapeA + 1;
    mix = shape - shapeA;
    narrow = 0;
  }

  /** Pick the mip band once per block from the frequency about to be played. */
  void selectMip(double freqHz) noexcept { mipOffset = bank->mipOffset(bank->mipFor(freqHz)); }

  /**
   * @param inc  phase increment per sample (frequency / sample rate)
   * @param pm   phase-modulation offset in cycles
   * @param pwm  pulse width, 0..1, used by the Square shape only — and, past
   *             Square, narrowed toward PULSE_WIDTH by how far along the shape is
   */
  double tick(double inc, double pm, double pwm) noexcept {
    const double out = shapeAt(phase + pm, pwm);
    advance(phase, inc);
    return out;
  }

 private:
  const WavetableBank* bank = nullptr;
  double sampleRate = 48000;

  double phase = 0;
  /** The two whole shapes being blended and how far from the first to the second. */
  int shapeA = OscShape::Tri;
  int shapeB = OscShape::Saw;
  double mix = 0;
  /** Past Square, how far the pulse has narrowed toward PULSE_WIDTH: 0 at Square, 1 at Pulse. */
  double narrow = 0;
  int mipOffset = 0;

  double pitchHz = 440;
  double tune = 0;
  double width = 0.5;
  double levelTarget = 1;
  PhaseReset phaseReset = PhaseReset::FromSilence;
  Smoother level;
  /** The increment the last block ended on; NaN until the first block, which starts on its own. */
  double lastInc = std::numeric_limits<double>::quiet_NaN();

  /** The phase signal's last value, so the next block measures its first step from it. */
  double lastPm = 0;

  /** The polyBLEP share a sync's step left for the next sample, which may be the next block's first. */
  double pendingBlep = 0;

  /** What a restart adds to the sample before it and the sample after it. */
  struct Smoothing {
    double now, next;
  };

  /**
   * The polyBLEP of a restart v of a sample after this one, from the old cycle (read at `from` this sample, moving by
   * inc) to a new one that starts at `to`. The step is between the ideal waves (idealAt). The tables smooth their own
   * edges (a saw's at phase 0, a square's at 0 and at its width), so an edge within a sample of the restart is already
   * partly in what they give, and is counted once: an edge the old cycle reaches first keeps its second half, one it
   * never reaches loses its first half, and one the new cycle starts on loses its second. When the old cycle ends just
   * where the new one starts (a slave at a whole multiple of its master) these cancel, and nothing is added.
   */
  Smoothing restart(double from, double to, double v, double inc) const noexcept {
    const double w = width + (PULSE_WIDTH - width) * narrow;
    from -= std::floor(from);
    to -= std::floor(to);
    const double end = from + v * inc;
    const bool wrapped = end >= 1;
    const double last = end - std::floor(end);
    const double step = idealAt(to, w) - idealAt(last, w);
    Smoothing out{step * polyBlepBefore(v), step * polyBlepAfter(v)};
    const double square = part(OscShape::Square), saw = part(OscShape::Saw);
    const double pulseJump = 2 * SAW_LEVEL * PULSE_SCALE * square;
    const double edges[2][2] = {{0, 2 * SAW_LEVEL * saw + pulseJump}, {w, -pulseJump}};
    for (const auto& [at, jump] : edges) {
      if (jump == 0) continue;
      const bool ahead = from < at;  // later in this cycle; otherwise in the next
      const bool reached = ahead ? (wrapped || last >= at) : (wrapped && last >= at);
      const double away = (ahead ? at - from : 1 - from + at) / inc;
      if (reached) out.next += jump * polyBlepAfter(away);
      else if (away <= 1) out.now -= jump * polyBlepBefore(away);
      const double since = to - at - std::floor(to - at);
      const double started = v - since / inc;
      if (started > 0) out.next -= jump * polyBlepAfter(started);
    }
    return out;
  }

  /** How much of a whole shape the blend holds, 0..1. */
  double part(int shape) const noexcept { return (shapeA == shape ? 1 - mix : 0) + (shapeB == shape ? mix : 0); }

  /** The wave at phase p (0..1) as it would be with no band-limiting, at the tables' levels. */
  double idealAt(double p, double w) const noexcept {
    const auto saw = [](double q) { return SAW_LEVEL * (1 - 2 * q); };
    double out = 0;
    if (const double k = part(OscShape::Sin); k > 0) out += k * std::sin(2 * PI * p);
    if (const double k = part(OscShape::Tri); k > 0) out += k * TRI_LEVEL * (p < 0.25 ? 4 * p : p < 0.75 ? 2 - 4 * p : 4 * p - 4);
    if (const double k = part(OscShape::Saw); k > 0) out += k * saw(p);
    if (const double k = part(OscShape::Square); k > 0) out += k * PULSE_SCALE * (saw(p) - saw(p >= w ? p - w : p - w + 1));
    return out;
  }

  /** A block's increments: where the glide starts, where it ends, and its step per sample. */
  struct Glide {
    double inc, from, step;
  };

  /** This block's glide from the last block's increment to this one's (the first block after reset starts on its own). */
  Glide glideFor(int n) const noexcept {
    const double inc = frequency() / sampleRate;
    const double from = std::isnan(lastInc) ? inc : lastInc;
    return {inc, from, n > 0 ? (inc - from) / n : 0};
  }

  /** Moves phase p on by inc, wrapped into 0..1; true when a new cycle started. */
  static bool advance(double& p, double inc) noexcept {
    p += inc;
    if (p >= 1) {
      p -= 1;
      return true;
    }
    if (p < 0) p += 1;
    return false;
  }

  /** How far into the sample a cycle started, (0, 1], from the phase before the step and the step taken. */
  static double syncFraction(double before, double inc) noexcept {
    const double v = (1 - before) / inc;
    return v > 1 ? 1 : (v > 0 ? v : 1);
  }

  /** A sync signal's value as a fraction of the sample, (0, 1], or 0 for none. */
  static double syncAt(float value) noexcept { return value > 0 ? (value < 1 ? value : 1) : 0; }

  /** The wave at phase p (any number of cycles): the shape blend at pulse width pwm, narrowed past Square. */
  double shapeAt(double p, double pwm) const noexcept {
    p -= std::floor(p);
    const double w = pwm + (PULSE_WIDTH - pwm) * narrow;
    double out = sample(shapeA, p, w);
    if (mix > 0) out += (sample(shapeB, p, w) - out) * mix;
    return out;
  }

  /**
   * The fastest the phase signal moves in this block, in cycles per sample: what it adds to (or takes from) the
   * oscillator's frequency at that moment. Takes the block's last value for the next block.
   */
  double sweep(const float* pm, int offset, int n) noexcept {
    double fastest = 0;
    double last = lastPm;
    for (int i = 0; i < n; i++) {
      const double now = pm[offset + i];
      const double moved = now > last ? now - last : last - now;
      if (moved > fastest) fastest = moved;
      last = now;
    }
    lastPm = last;
    return fastest;
  }

  /** One tonal shape at phase p. */
  double sample(int shape, double p, double pwm) const noexcept {
    switch (shape) {
      case OscShape::Tri:
        return readTable(bank->tri, mipOffset, p);
      case OscShape::Saw:
        return readTable(bank->saw, mipOffset, p);
      case OscShape::Square: {
        // P(x) = ½(s(x) - s(x-w)), with s the band-limited saw — which falls,
        // so the difference is a zero-mean pulse with no DC term to remove.
        // Halved, a square (w = ½) has the sine's fundamental, at ±π/4; a
        // narrower pulse has less, as it should. This polarity (rather than
        // the mirror image) keeps the pulse's fundamental in phase with the
        // saw's, so the Saw → Square morph fills in rather than cancelling
        // halfway.
        double q = p - pwm;
        q -= std::floor(q);
        return PULSE_SCALE * (readTable(bank->saw, mipOffset, p) - readTable(bank->saw, mipOffset, q));
      }
      default:
        return readTable(bank->sine, 0, p);
    }
  }
};

}  // namespace dsp
