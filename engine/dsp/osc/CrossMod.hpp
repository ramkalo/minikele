/**
 * Cross mod: up to two modulators, each at its own amount, summed into one phase signal for an oscillator's Phase input.
 *
 * Amount 1 — how hard modulator 1 pushes the carrier's phase, 0..1.
 * Amount 2 — modulator 2's, the same.
 *
 * The output is a phase offset in cycles, one value per sample:
 *
 *   out = (amount1 × mod1 + amount2 × mod2) × FM_MAX_INDEX / 2π
 *
 * so a full-scale modulator (±1) at amount 1 swings the carrier's phase by FM_MAX_INDEX radians either way, the FM
 * operators' own ceiling (fmAlgorithms.hpp). A modulator is read as it arrives, its own level included: a quieter
 * modulator pushes less. A modulator that is not wired (null) is silence. Each amount glides over
 * CROSS_MOD_SMOOTH_MS, so a moved amount does not step. No allocation after construction.
 */
#pragma once

#include "../util/math.hpp"
#include "fmAlgorithms.hpp"

namespace dsp {

/** The glide on each amount, in ms. */
constexpr double CROSS_MOD_SMOOTH_MS = 5;
/** Cycles of phase a full-scale modulator swings the carrier at amount 1. */
constexpr double CROSS_MOD_CYCLES = FM_MAX_INDEX / (2 * PI);

class CrossMod {
 public:
  void prepare(double sampleRate) {
    smooth1.prepare(sampleRate, CROSS_MOD_SMOOTH_MS);
    smooth2.prepare(sampleRate, CROSS_MOD_SMOOTH_MS);
    reset();
  }

  /** Jumps both amounts to their targets, with no glide. */
  void reset() noexcept {
    smooth1.reset(amount1);
    smooth2.reset(amount2);
  }

  /** Amount 1 and Amount 2, each 0..1. Block-rate. */
  void setParams(double amount1, double amount2) noexcept {
    this->amount1 = clamp(amount1, 0, 1);
    this->amount2 = clamp(amount2, 0, 1);
  }

  /** Writes n samples of the phase signal into out from offset (overwriting); mod1 and mod2 are read, null is silence. */
  void process(const float* mod1, const float* mod2, float* out, int offset, int n) DSP_NONBLOCKING {
    for (int s = 0; s < n; s++) {
      const int i = offset + s;
      const double a1 = smooth1.step(amount1);
      const double a2 = smooth2.step(amount2);
      const double sum = (mod1 ? a1 * mod1[i] : 0.0) + (mod2 ? a2 * mod2[i] : 0.0);
      out[i] = static_cast<float>(sum * CROSS_MOD_CYCLES);
    }
  }

 private:
  Smoother smooth1;
  Smoother smooth2;
  double amount1 = 0;
  double amount2 = 0;
};

}  // namespace dsp
