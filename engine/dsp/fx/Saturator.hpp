/**
 * The saturation, as simple as it comes: the signal driven into a tanh,
 * Drive the gain into it (unity to DRIVE_MAX), Mix the wet/dry (passed to process()).
 * Stateless, so nothing to prepare or reset beyond the shape.
 *
 * Mono: one buffer in, processed in place. A saturator after a level pan would squeeze both sides toward full scale and
 * erase the pan, so it runs on one pathway before any panning.
 */
#pragma once

#include <cmath>

#include "../util/math.hpp"

namespace dsp {

/** The gain at full drive, as an amplitude: 16×, +24 dB. */
constexpr double DRIVE_MAX = 16;

/** The gain a drive setting puts into the curve. */
inline double driveGain(double drive) noexcept {
  const double d = drive < 0 ? 0 : drive > 1 ? 1 : drive;
  return 1 + d * (DRIVE_MAX - 1);
}

/** The curve itself, so the UI can draw the same one. */
inline double saturate(double x, double gain) noexcept { return std::tanh(x * gain); }

class Saturator {
 public:
  void prepare(double /*sampleRate*/) { gain = 1; }

  void reset() noexcept {}

  void setParams(double drive) noexcept { gain = driveGain(drive); }

  void process(float* buf, int offset, int n, double mix) DSP_NONBLOCKING {
    const double wet = mix;
    const double dry = 1 - mix;
    const double g = gain;
    for (int s = 0; s < n; s++) {
      const double x = buf[offset + s];
      buf[offset + s] = static_cast<float>(x * dry + std::tanh(x * g) * wet);
    }
  }

 private:
  double gain = 1;
};

}  // namespace dsp
