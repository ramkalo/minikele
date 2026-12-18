/**
 * Custom wavetable oscillator: plays a band-limited morphing wavetable of 1..64 harmonic frames (each 64 partials,
 * imported via `lemnos-wavetable/1` and baked into Engine.hpp).
 *
 * Position (0..1) morphs continuously across the loaded frames (0 = frame 0, 1 = last frame), crossfading adjacent
 * band-limited mip-mapped tables so sweeps are click-free and alias-free at every pitch.
 */
#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "../util/PolyBlep.hpp"
#include "../util/math.hpp"
#include "WavetableOscillator.hpp"

namespace dsp {

constexpr int CUSTOM_WT_PARTIALS = 64;
constexpr int CUSTOM_WT_MAX_FRAMES = 64;
constexpr int CUSTOM_WT_TABLE_SIZE = 512;
constexpr int CUSTOM_WT_TABLE_MASK = CUSTOM_WT_TABLE_SIZE - 1;
constexpr int CUSTOM_WT_STRIDE = CUSTOM_WT_TABLE_SIZE + 1;
constexpr int CUSTOM_WT_MIPS = 11;
constexpr double CUSTOM_WT_BASE_F0 = 20.0;

class CustomWavetableOscillator {
 public:
  /**
   * Loads 1..CUSTOM_WT_MAX_FRAMES harmonic frames, each CUSTOM_WT_PARTIALS floats (partials 1..64).
   * Call before prepare() (or call prepare() again after changing frames). Never call from the audio path.
   */
  void setFrames(const float* data, int count) {
    frameCount = count < 1 ? 1 : (count > CUSTOM_WT_MAX_FRAMES ? CUSTOM_WT_MAX_FRAMES : count);
    harmonics.assign(static_cast<std::size_t>(frameCount) * CUSTOM_WT_PARTIALS, 0.0f);
    if (!data || count < 1) {
      harmonics[0] = 1.0f;  // default sine
    } else {
      for (int f = 0; f < frameCount; f++) {
        double energy = 0.0;
        for (int h = 0; h < CUSTOM_WT_PARTIALS; h++) {
          const double a = clamp(static_cast<double>(data[f * CUSTOM_WT_PARTIALS + h]), 0.0, 1.0);
          energy += a * a;
        }
        const double scale = energy > 1.0 ? 1.0 / std::sqrt(energy) : 1.0;
        for (int h = 0; h < CUSTOM_WT_PARTIALS; h++) {
          const double a = clamp(static_cast<double>(data[f * CUSTOM_WT_PARTIALS + h]), 0.0, 1.0);
          harmonics[static_cast<std::size_t>(f) * CUSTOM_WT_PARTIALS + h] = static_cast<float>(a * scale);
        }
      }
    }
    if (prepared) buildTables();
  }

  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    if (harmonics.empty()) setFrames(nullptr, 0);
    prepared = true;
    buildTables();
    level.prepare(sampleRate);
    reset();
  }

  void reset() noexcept {
    phase = 0.0;
    lastPm = 0.0;
    lastInc = std::numeric_limits<double>::quiet_NaN();
    level.reset(levelTarget);
    pendingBlep = 0.0;
  }

  void noteOn(bool sounding = false, double startPhase = 0.0) noexcept {
    if (phaseReset == PhaseReset::Reset || (phaseReset == PhaseReset::FromSilence && !sounding)) setPhase(startPhase);
  }

  void setPitch(double hz) noexcept { pitchHz = hz > 0.0 ? hz : 0.0; }
  void setPhase(double p) noexcept { phase = p - std::floor(p); }

  void setParams(double position, double octave = 0, double semitones = 0, double cents = 0, double pitch = 0,
                 double level = 1, double phaseReset = 2) noexcept {
    pos = clamp(position, 0.0, 1.0);
    tune = clamp(roundHalfUp(octave), -OCTAVE_RANGE, OCTAVE_RANGE) * 12
        + clamp(roundHalfUp(semitones), -SEMITONE_RANGE, SEMITONE_RANGE)
        + clamp(cents, -CENTS_RANGE, CENTS_RANGE) * 0.01 + clamp(pitch, -PITCH_RANGE, PITCH_RANGE);
    levelTarget = clamp(level, 0.0, 1.0);
    this->phaseReset = static_cast<PhaseReset>(static_cast<int>(clamp(roundHalfUp(phaseReset), 0, 2)));
  }

  double frequency() const noexcept {
    const double hz = transpose(pitchHz, tune), nyquist = sampleRate * 0.5;
    return hz < nyquist ? hz : nyquist;
  }

  void process(float* out, int offset, int n, const float* pm = nullptr, const float* sync = nullptr) DSP_NONBLOCKING {
    if (n <= 0 || tables.empty()) return;
    const Glide glide = glideFor(n);
    if (std::isnan(lastInc)) level.reset(levelTarget);

    const double maxFreq = ((glide.from > glide.inc ? glide.from : glide.inc) + (pm ? sweep(pm, offset, n) : 0.0)) * sampleRate;
    const int mip = mipFor(maxFreq);

    const double scaled = pos * static_cast<double>(frameCount - 1);
    const int f0 = static_cast<int>(std::floor(scaled));
    const int f1 = f0 + 1 < frameCount ? f0 + 1 : f0;
    const double frac = scaled - f0;
    const int off0 = (f0 * CUSTOM_WT_MIPS + mip) * CUSTOM_WT_STRIDE;
    const int off1 = (f1 * CUSTOM_WT_MIPS + mip) * CUSTOM_WT_STRIDE;

    double current = glide.from;
    for (int i = 0; i < n; i++) {
      current += glide.step;
      const double offsetNow = pm ? pm[offset + i] : 0.0;
      const double v = sync ? syncAt(sync[offset + i]) : 0.0;
      const double p = phase + offsetNow;
      double y = sampleFrame(off0, off1, frac, p) + pendingBlep;
      pendingBlep = 0.0;
      if (v > 0.0) {
        const double endPhase = p + v * current;
        const double step = sampleFrame(off0, off1, frac, offsetNow) - sampleFrame(off0, off1, frac, endPhase);
        y += step * polyBlepBefore(v);
        pendingBlep = step * polyBlepAfter(v);
        phase = (1.0 - v) * current;
      } else {
        advance(phase, current);
      }
      out[offset + i] = static_cast<float>(y * level.step(levelTarget));
    }
    lastInc = glide.inc;
  }

  void predictSync(float* out, int offset, int n, const float* sync = nullptr) const DSP_NONBLOCKING {
    const Glide glide = glideFor(n);
    double p = phase;
    double current = glide.from;
    for (int i = 0; i < n; i++) {
      current += glide.step;
      const double v = sync ? syncAt(sync[offset + i]) : 0.0;
      if (v > 0.0) {
        p = (1.0 - v) * current;
        out[offset + i] = static_cast<float>(v);
      } else {
        const double before = p;
        out[offset + i] = advance(p, current) ? static_cast<float>(syncFraction(before, current)) : 0.0f;
      }
    }
  }

  int getFrameCount() const noexcept { return frameCount; }

 private:
  struct Glide {
    double inc, from, step;
  };

  void buildTables() {
    std::array<float, CUSTOM_WT_TABLE_SIZE> sinTab;
    for (int i = 0; i < CUSTOM_WT_TABLE_SIZE; i++)
      sinTab[i] = static_cast<float>(std::sin((2.0 * PI * i) / CUSTOM_WT_TABLE_SIZE));

    tables.assign(static_cast<std::size_t>(frameCount) * CUSTOM_WT_MIPS * CUSTOM_WT_STRIDE, 0.0f);
    const double nyquist = sampleRate * 0.5;
    for (int m = 0; m < CUSTOM_WT_MIPS; m++) {
      const double topF0 = CUSTOM_WT_BASE_F0 * std::pow(2.0, m + 1);
      int maxH = static_cast<int>(std::floor(nyquist / topF0));
      if (maxH > CUSTOM_WT_PARTIALS) maxH = CUSTOM_WT_PARTIALS;
      if (maxH < 1) maxH = 1;
      for (int f = 0; f < frameCount; f++) {
        const int base = (f * CUSTOM_WT_MIPS + m) * CUSTOM_WT_STRIDE;
        const int hBase = f * CUSTOM_WT_PARTIALS;
        for (int h = 1; h <= maxH; h++) {
          const float a = harmonics[static_cast<std::size_t>(hBase + h - 1)];
          if (a == 0.0f) continue;
          for (int i = 0; i < CUSTOM_WT_TABLE_SIZE; i++)
            tables[static_cast<std::size_t>(base + i)] += a * sinTab[(h * i) & CUSTOM_WT_TABLE_MASK];
        }
        tables[static_cast<std::size_t>(base + CUSTOM_WT_TABLE_SIZE)] = tables[static_cast<std::size_t>(base)];
      }
    }
  }

  int mipFor(double freqHz) const noexcept {
    if (!(freqHz > CUSTOM_WT_BASE_F0)) return 0;
    const double m = std::floor(std::log2(freqHz / CUSTOM_WT_BASE_F0));
    return m < 0 ? 0 : (m >= CUSTOM_WT_MIPS ? CUSTOM_WT_MIPS - 1 : static_cast<int>(m));
  }

  double readAt(int off, double p) const noexcept {
    p -= std::floor(p);
    const double x = p * CUSTOM_WT_TABLE_SIZE;
    const int i = static_cast<int>(x);
    const double f = x - i;
    const int idx = off + (i & CUSTOM_WT_TABLE_MASK);
    return tables[static_cast<std::size_t>(idx)] + (tables[static_cast<std::size_t>(idx + 1)] - tables[static_cast<std::size_t>(idx)]) * f;
  }

  double sampleFrame(int off0, int off1, double frac, double p) const noexcept {
    const double a = readAt(off0, p);
    if (frac <= 0.0 || off0 == off1) return a;
    return a + (readAt(off1, p) - a) * frac;
  }

  Glide glideFor(int n) const noexcept {
    const double inc = frequency() / sampleRate;
    const double from = std::isnan(lastInc) ? inc : lastInc;
    return {inc, from, n > 0 ? (inc - from) / n : 0};
  }

  static bool advance(double& p, double inc) noexcept {
    p += inc;
    if (p >= 1.0) { p -= 1.0; return true; }
    if (p < 0.0) p += 1.0;
    return false;
  }

  static double syncFraction(double before, double inc) noexcept {
    const double v = (1.0 - before) / inc;
    return v > 1.0 ? 1.0 : (v > 0.0 ? v : 1.0);
  }

  static double syncAt(float value) noexcept { return value > 0.0f ? (value < 1.0f ? value : 1.0) : 0.0; }

  double sweep(const float* pm, int offset, int n) noexcept {
    double fastest = 0.0, last = lastPm;
    for (int i = 0; i < n; i++) {
      const double now = pm[offset + i];
      const double moved = now > last ? now - last : last - now;
      if (moved > fastest) fastest = moved;
      last = now;
    }
    lastPm = last;
    return fastest;
  }

  double sampleRate = 48000.0;
  double pitchHz = 440.0;
  double tune = 0.0;
  double pos = 0.0;
  double phase = 0.0;
  double lastInc = std::numeric_limits<double>::quiet_NaN();
  double lastPm = 0.0;
  double pendingBlep = 0.0;
  double levelTarget = 1.0;
  Smoother level;
  PhaseReset phaseReset = PhaseReset::FromSilence;
  int frameCount = 1;
  bool prepared = false;
  std::vector<float> harmonics;
  std::vector<float> tables;
};

}  // namespace dsp
