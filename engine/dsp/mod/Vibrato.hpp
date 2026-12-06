/**
 * Vibrato LFO: one sine, two outputs, each at its own intensity.
 *
 * Rate        — 0.01..20 Hz (the LFO's reach, lfoMath.hpp).
 * Intensity 1 — 0..1: the depth of the first output.
 * Intensity 2 — 0..1: the depth of the second output.
 *
 * Each output is intensity · sin(2π · phase), so it swings −intensity..+intensity around 0 and both share one phase.
 * A host points each output at what should wobble: normally a level (tremolo) and a pitch (vibrato). The cycle runs
 * free: notes do not restart it.
 *
 * No allocation after construction; setParams() is block-rate. The intensities glide over LFO_GLIDE_MS, so moving them
 * never steps an output; a rate change keeps the phase continuous.
 */
#pragma once

#include <cmath>

#include "../util/math.hpp"
#include "lfoMath.hpp"

namespace dsp {

class Vibrato {
 public:
  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    glide = 1 - std::exp(-1 / (sampleRate * LFO_GLIDE_MS * 0.001));
    reset();
  }

  void reset() noexcept {
    phase = 0;
    for (int i = 0; i < 2; i++) now[i] = intensity[i];
  }

  /** Rate in Hz, Intensity 1 and 2 each 0..1. Block-rate. */
  void setParams(double rate, double intensity1, double intensity2) noexcept {
    inc = clamp(rate, LFO_RATE_MIN, LFO_RATE_MAX) / sampleRate;
    intensity[0] = clamp(intensity1, 0, 1);
    intensity[1] = clamp(intensity2, 0, 1);
  }

  /** Where in its cycle the sine is, 0..1. */
  double currentPhase() const noexcept { return phase; }

  /** The current value of an output (0 or 1), −1..1. */
  double value(int output) const noexcept { return now[output] * std::sin(2 * PI * phase); }

  /** Per-sample outputs, n samples from offset (overwriting). Either buffer may be null: that output is not written. */
  void process(float* out1, float* out2, int offset, int n) DSP_NONBLOCKING {
    for (int i = 0; i < n; i++) {
      now[0] += (intensity[0] - now[0]) * glide;
      now[1] += (intensity[1] - now[1]) * glide;
      const double wave = std::sin(2 * PI * phase);
      if (out1) out1[offset + i] = static_cast<float>(now[0] * wave);
      if (out2) out2[offset + i] = static_cast<float>(now[1] * wave);
      step(1);
    }
  }

  /** Advance n samples without evaluating each one. The glides land where n steps of them would. */
  void advance(int n) DSP_NONBLOCKING {
    const double k = 1 - std::pow(1 - glide, n);
    now[0] += (intensity[0] - now[0]) * k;
    now[1] += (intensity[1] - now[1]) * k;
    step(n);
  }

 private:
  double sampleRate = 48000;

  double phase = 0;
  double inc = 5.0 / 48000;

  double intensity[2] = {0, 0};
  double now[2] = {0, 0};
  double glide = 1;

  void step(int n) noexcept {
    phase += inc * n;
    phase -= std::floor(phase);
  }
};

}  // namespace dsp
