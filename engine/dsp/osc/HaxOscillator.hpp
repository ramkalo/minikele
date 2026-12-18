/**
 * The HAX harmonic oscillator: a band-limited additive wavetable oscillator driven by a Fundamental level plus four
 * harmonic boxes. Each box smoothly selects a harmonic sequence (0..12, crossfading adjacent masks over partials 2..64),
 * a drop-off curve (0..6, crossfading adjacent roll-off weights), and a Mix (0..1).
 *
 * Overlapping partials (including duplicate box selections) are averaged rather than stacked above 1:
 *   A(1) = fundamental
 *   A(n) = sum(m_i * M_i(n) * D_i(n)) / max(1, sum(m_i * M_i(n)))   for n = 2..64
 *
 * The active band-limited single-cycle table is rebuilt only when the harmonic parameters or the Nyquist partial limit
 * change, and crossfaded smoothly across the block from the previous table so sweeps never click.
 */
#pragma once

#include <array>
#include <cmath>
#include <limits>

#include "../util/PolyBlep.hpp"
#include "../util/math.hpp"
#include "WavetableOscillator.hpp"

namespace dsp {

constexpr int HAX_SLOTS = 4;
constexpr int HAX_PARTIALS = 64;
constexpr int HAX_SEQUENCE_COUNT = 13;
constexpr int HAX_DROPOFF_COUNT = 7;
constexpr double HAX_START_MIN = 1.0;
constexpr double HAX_START_MAX = 7.0;
constexpr int HAX_TABLE_SIZE = 2048;
constexpr int HAX_TABLE_MASK = HAX_TABLE_SIZE - 1;
constexpr double HAX_EXP_RATE = 0.22;

namespace hax_detail {

inline bool isPrime(int n) noexcept {
  if (n < 2) return false;
  if (n == 2 || n == 3) return true;
  if (n % 2 == 0 || n % 3 == 0) return false;
  for (int i = 5; i * i <= n; i += 6)
    if (n % i == 0 || n % (i + 2) == 0) return false;
  return true;
}

inline bool isMajTriad(int n) noexcept {
  if (n < 2) return false;
  if (n == 3) return false;
  while ((n & 1) == 0) n >>= 1;
  return n == 1 || n == 3 || n == 5;
}

inline bool isOctFifth(int n) noexcept {
  if (n < 2) return false;
  while ((n & 1) == 0) n >>= 1;
  return n == 1 || n == 3;
}

inline bool isFibonacci(int n) noexcept {
  return n == 2 || n == 3 || n == 5 || n == 8 || n == 13 || n == 21 || n == 34 || n == 55;
}

inline bool isPow2(int n) noexcept { return n >= 2 && (n & (n - 1)) == 0; }

inline bool isSquare(int n) noexcept {
  if (n < 4) return false;
  const int r = static_cast<int>(std::sqrt(static_cast<double>(n)) + 0.5);
  return r * r == n;
}

/** Binary membership of partial `n` (2..HAX_PARTIALS) in sequence `seq` (0..12). */
inline double sequenceMask(int seq, int n) noexcept {
  if (n < 2 || n > HAX_PARTIALS) return 0.0;
  switch (seq) {
    case 0:  // Even
      return (n % 2 == 0) ? 1.0 : 0.0;
    case 1:  // Odd
      return (n % 2 == 1) ? 1.0 : 0.0;
    case 2:  // Prime
      return isPrime(n) ? 1.0 : 0.0;
    case 3:  // Non-prime
      return (n >= 4 && !isPrime(n)) ? 1.0 : 0.0;
    case 4:  // MajTriad
      return isMajTriad(n) ? 1.0 : 0.0;
    case 5:  // Oct+5th
      return isOctFifth(n) ? 1.0 : 0.0;
    case 6:  // Fibonacci
      return isFibonacci(n) ? 1.0 : 0.0;
    case 7:  // Pow2
      return isPow2(n) ? 1.0 : 0.0;
    case 8:  // Squares
      return isSquare(n) ? 1.0 : 0.0;
    case 9:  // 3X
      return (n % 3 == 0) ? 1.0 : 0.0;
    case 10:  // 4X
      return (n % 4 == 0) ? 1.0 : 0.0;
    case 11:  // 5X
      return (n % 5 == 0) ? 1.0 : 0.0;
    case 12:  // 6X
      return (n % 6 == 0) ? 1.0 : 0.0;
    default:
      return 0.0;
  }
}

/** Drop-off curve `curve` (0..6) at partial `n` (1..HAX_PARTIALS). */
inline double dropOffWeight(int curve, int n) noexcept {
  const double d = static_cast<double>(n);
  switch (curve) {
    case 0:  // Flat
      return 1.0;
    case 1:  // 1/sqrt(n)
      return 1.0 / std::sqrt(d);
    case 2:  // 1/n
      return 1.0 / d;
    case 3:  // Exp
      return std::exp(-HAX_EXP_RATE * (d - 1.0));
    case 4:  // 1/n^2
      return 1.0 / (d * d);
    case 5:  // 1/n^3
      return 1.0 / (d * d * d);
    case 6:  // 1/n^4
      return 1.0 / (d * d * d * d);
    default:
      return 1.0;
  }
}

}  // namespace hax_detail

struct HaxSlot {
  double mix = 0.0;
  double harmonic = 0.0;
  double dropOff = 2.0;
  double start = 1.0;
};

/**
 * Computes raw (pre-RMS-normalization) partial amplitudes `out[0..HAX_PARTIALS-1]` for partials `1..HAX_PARTIALS`.
 * Shared between DSP synthesis and parity tests against `library/ui/hax-display.js`.
 */
inline void computeHaxAmplitudes(double fundamental, const HaxSlot slots[HAX_SLOTS], double out[HAX_PARTIALS]) noexcept {
  out[0] = clamp(fundamental, 0.0, 1.0);
  double m[HAX_SLOTS], st[HAX_SLOTS];
  int h0[HAX_SLOTS], h1[HAX_SLOTS], d0[HAX_SLOTS], d1[HAX_SLOTS];
  double hf[HAX_SLOTS], df[HAX_SLOTS];
  int rank0[HAX_SLOTS] = {}, rank1[HAX_SLOTS] = {};
  for (int s = 0; s < HAX_SLOTS; s++) {
    m[s] = clamp(slots[s].mix, 0.0, 1.0);
    st[s] = clamp(slots[s].start, HAX_START_MIN, HAX_START_MAX);
    const double h = clamp(slots[s].harmonic, 0.0, static_cast<double>(HAX_SEQUENCE_COUNT - 1));
    h0[s] = static_cast<int>(std::floor(h));
    h1[s] = h0[s] + 1 < HAX_SEQUENCE_COUNT ? h0[s] + 1 : h0[s];
    hf[s] = h - h0[s];
    const double d = clamp(slots[s].dropOff, 0.0, static_cast<double>(HAX_DROPOFF_COUNT - 1));
    d0[s] = static_cast<int>(std::floor(d));
    d1[s] = d0[s] + 1 < HAX_DROPOFF_COUNT ? d0[s] + 1 : d0[s];
    df[s] = d - d0[s];
  }
  for (int n = 2; n <= HAX_PARTIALS; n++) {
    double num = 0.0;
    double den = 0.0;
    for (int s = 0; s < HAX_SLOTS; s++) {
      if (m[s] <= 0.0) continue;
      double m0 = 0.0;
      if (hax_detail::sequenceMask(h0[s], n) > 0.0) {
        rank0[s]++;
        m0 = clamp(static_cast<double>(rank0[s]) - (st[s] - 1.0), 0.0, 1.0);
      }
      double m1 = 0.0;
      if (hax_detail::sequenceMask(h1[s], n) > 0.0) {
        rank1[s]++;
        m1 = clamp(static_cast<double>(rank1[s]) - (st[s] - 1.0), 0.0, 1.0);
      }
      const double mask = m0 * (1.0 - hf[s]) + m1 * hf[s];
      if (mask <= 0.0) continue;
      const double weight = m[s] * mask;
      const double drop = hax_detail::dropOffWeight(d0[s], n) * (1.0 - df[s]) + hax_detail::dropOffWeight(d1[s], n) * df[s];
      num += weight * drop;
      den += weight;
    }
    out[n - 1] = den > 1.0 ? num / den : num;
  }
}

class HaxOscillator {
 public:
  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    for (int i = 0; i < HAX_TABLE_SIZE; i++)
      sinTable[i] = static_cast<float>(std::sin((2.0 * PI * i) / HAX_TABLE_SIZE));
    level.prepare(sampleRate);
    reset();
  }

  void reset() noexcept {
    phase = 0;
    lastPm = 0;
    lastInc = std::numeric_limits<double>::quiet_NaN();
    level.reset(levelTarget);
    pendingBlep = 0;
    activeTable = 0;
    lastMaxH = -1;
    spectrumDirty = true;
    tableReady = false;
  }

  void noteOn(bool sounding = false, double startPhase = 0) noexcept {
    if (phaseReset == PhaseReset::Reset || (phaseReset == PhaseReset::FromSilence && !sounding)) setPhase(startPhase);
  }

  void setPitch(double hz) noexcept { pitchHz = hz > 0 ? hz : 0; }

  void setPhase(double p) noexcept { phase = p - std::floor(p); }

  void setParams(double fundamental, const HaxSlot newSlots[HAX_SLOTS], double octave = 0, double semitones = 0,
                 double cents = 0, double pitch = 0, double level = 1, double phaseReset = 2) noexcept {
    const double f = clamp(fundamental, 0.0, 1.0);
    if (f != this->fundamental) {
      this->fundamental = f;
      spectrumDirty = true;
    }
    for (int s = 0; s < HAX_SLOTS; s++) {
      const double m = clamp(newSlots[s].mix, 0.0, 1.0);
      const double h = clamp(newSlots[s].harmonic, 0.0, static_cast<double>(HAX_SEQUENCE_COUNT - 1));
      const double d = clamp(newSlots[s].dropOff, 0.0, static_cast<double>(HAX_DROPOFF_COUNT - 1));
      const double st = clamp(newSlots[s].start, HAX_START_MIN, HAX_START_MAX);
      if (m != slots[s].mix || h != slots[s].harmonic || d != slots[s].dropOff || st != slots[s].start) {
        slots[s] = {m, h, d, st};
        spectrumDirty = true;
      }
    }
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
    if (n <= 0) return;
    const Glide glide = glideFor(n);
    const bool firstBlock = std::isnan(lastInc);
    if (firstBlock) level.reset(levelTarget);

    const double maxFreq = ((glide.from > glide.inc ? glide.from : glide.inc) + (pm ? sweep(pm, offset, n) : 0)) * sampleRate;
    const int maxH = maxHarmonicFor(maxFreq);

    bool crossfade = false;
    int prevTable = activeTable;
    if (spectrumDirty || maxH != lastMaxH || !tableReady) {
      if (spectrumDirty) {
        computeHaxAmplitudes(fundamental, slots, amps);
        double energy = 0.0;
        for (int i = 0; i < HAX_PARTIALS; i++) energy += amps[i] * amps[i];
        normScale = energy > 1.0 ? 1.0 / std::sqrt(energy) : 1.0;
        spectrumDirty = false;
      }
      const int nextTable = tableReady ? (1 - activeTable) : 0;
      buildTable(tables[nextTable], maxH);
      lastMaxH = maxH;
      if (tableReady && !firstBlock) {
        prevTable = activeTable;
        activeTable = nextTable;
        crossfade = true;
      } else {
        activeTable = nextTable;
        tableReady = true;
      }
    }

    const double invN = 1.0 / static_cast<double>(n);
    double current = glide.from;
    for (int i = 0; i < n; i++) {
      current += glide.step;
      const double offsetNow = pm ? pm[offset + i] : 0.0;
      const double v = sync ? syncAt(sync[offset + i]) : 0.0;
      const double p = phase + offsetNow;
      double y = readBuf(tables[activeTable], p);
      if (crossfade) {
        const double fade = static_cast<double>(i + 1) * invN;
        const double yPrev = readBuf(tables[prevTable], p);
        y = yPrev + (y - yPrev) * fade;
      }
      y += pendingBlep;
      pendingBlep = 0.0;
      if (v > 0.0) {
        const double endPhase = p + v * current;
        const double step = readBuf(tables[activeTable], offsetNow) - readBuf(tables[activeTable], endPhase);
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

 private:
  struct Glide {
    double inc, from, step;
  };

  Glide glideFor(int n) const noexcept {
    const double inc = frequency() / sampleRate;
    const double from = std::isnan(lastInc) ? inc : lastInc;
    return {inc, from, n > 0 ? (inc - from) / n : 0};
  }

  int maxHarmonicFor(double freqHz) const noexcept {
    if (!(freqHz > 0.0)) return HAX_PARTIALS;
    const double nyquist = sampleRate * 0.5;
    int maxH = static_cast<int>(std::floor(nyquist / freqHz));
    if (maxH > HAX_PARTIALS) maxH = HAX_PARTIALS;
    if (maxH < 0) maxH = 0;
    return maxH;
  }

  void buildTable(std::array<float, HAX_TABLE_SIZE + 1>& dst, int maxH) const noexcept {
    for (int i = 0; i < HAX_TABLE_SIZE; i++) dst[i] = 0.0f;
    for (int h = 1; h <= maxH; h++) {
      const double a = amps[h - 1] * normScale;
      if (a == 0.0) continue;
      for (int i = 0; i < HAX_TABLE_SIZE; i++)
        dst[i] += static_cast<float>(a * sinTable[(h * i) & HAX_TABLE_MASK]);
    }
    dst[HAX_TABLE_SIZE] = dst[0];
  }

  static double readBuf(const std::array<float, HAX_TABLE_SIZE + 1>& buf, double p) noexcept {
    p -= std::floor(p);
    const double x = p * HAX_TABLE_SIZE;
    const int i = static_cast<int>(x);
    const double f = x - i;
    const int idx = i & HAX_TABLE_MASK;
    return buf[idx] + (buf[idx + 1] - buf[idx]) * f;
  }

  static bool advance(double& p, double inc) noexcept {
    p += inc;
    if (p >= 1.0) {
      p -= 1.0;
      return true;
    }
    if (p < 0.0) p += 1.0;
    return false;
  }

  static double syncFraction(double before, double inc) noexcept {
    const double v = (1.0 - before) / inc;
    return v > 1.0 ? 1.0 : (v > 0.0 ? v : 1.0);
  }

  static double syncAt(float value) noexcept { return value > 0.0f ? (value < 1.0f ? value : 1.0) : 0.0; }

  double sweep(const float* pm, int offset, int n) noexcept {
    double fastest = 0.0;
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

  double sampleRate = 48000.0;
  double pitchHz = 440.0;
  double tune = 0.0;
  double fundamental = 1.0;
  HaxSlot slots[HAX_SLOTS] = {{0.5, 0.0, 2.0, 1.0}, {0.0, 1.0, 2.0, 1.0}, {0.0, 2.0, 2.0, 1.0}, {0.0, 4.0, 2.0, 1.0}};
  double amps[HAX_PARTIALS] = {};
  double normScale = 1.0;
  bool spectrumDirty = true;
  bool tableReady = false;
  int lastMaxH = -1;
  int activeTable = 0;
  std::array<float, HAX_TABLE_SIZE> sinTable = {};
  std::array<float, HAX_TABLE_SIZE + 1> tables[2] = {};
  double phase = 0.0;
  double lastInc = std::numeric_limits<double>::quiet_NaN();
  double lastPm = 0.0;
  double pendingBlep = 0.0;
  double levelTarget = 1.0;
  Smoother level;
  PhaseReset phaseReset = PhaseReset::FromSilence;
};

}  // namespace dsp
