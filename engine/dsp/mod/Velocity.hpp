/**
 * Velocity: the velocity a note was played at as one modulation output, 0..1 (0..100), set at note-on and held for the
 * note (the mod mode source "VEL"). A curve from the softest note to the hardest (util/responseCurve.hpp):
 *
 *   out = responseCurve(velocity, Bend, Low, High)
 *
 * Low is the output at the softest note, High at the hardest, and Bend bows the curve between them (0 straight, −1 rises
 * fast and levels off, +1 starts slow and rises late). Low above High falls: harder notes give less. Several can run at
 * once, each with its own curve, so each target answers velocity its own way. Pure state and arithmetic; nothing allocates.
 */
#pragma once

#include "../util/math.hpp"
#include "../util/responseCurve.hpp"

namespace dsp {

constexpr double VELOCITY_LOW_DEFAULT = 0;
constexpr double VELOCITY_HIGH_DEFAULT = 1;
constexpr double VELOCITY_BEND_DEFAULT = 0;

class VelocitySource {
 public:
  /** Low and High 0..1, Bend −1..1. */
  void setParams(double lowValue, double highValue, double bendValue) noexcept {
    low = clamp(lowValue, 0, 1);
    high = clamp(highValue, 0, 1);
    bend = clamp(bendValue, -1, 1);
  }

  /** A note starts at `noteVelocity` (0..1); its value holds until the next. */
  void noteOn(double noteVelocity) noexcept { velocity = clamp(noteVelocity, 0, 1); }

  /** The output now, 0..1: the held velocity through the curve. */
  double value() const noexcept { return responseCurve(velocity, bend, low, high); }

 private:
  double low = VELOCITY_LOW_DEFAULT;
  double high = VELOCITY_HIGH_DEFAULT;
  double bend = VELOCITY_BEND_DEFAULT;
  double velocity = 1;
};

}  // namespace dsp
