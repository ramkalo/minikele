/**
 * Key tracking: the key a note was played on as a modulation source (the mod mode source "KEY"), set at note-on and held
 * for the note. It follows the key, not the pitch: glide and pitch bend never move it.
 *
 * Three steps:
 *   The curve      how far along the keyboard the key is, bowed by Curve (util/responseCurve.hpp), 0..1:
 *                    u = responseCurve(key / 127, Curve)
 *   The direction  Rising keeps it, Falling turns it over: u = 1 − u, so the lowest key gets the curve's top.
 *   The window     where that 0..1 lands, between the Polarity Window's two lines Low and High (−1..1), scaled by
 *                  Intensity:
 *                    out = Intensity · (Low + (High − Low) · u)
 *
 * Pure state and arithmetic; nothing allocates.
 */
#pragma once

#include "../util/math.hpp"
#include "../util/responseCurve.hpp"

namespace dsp {

constexpr double KEYTRACK_HIGHEST_KEY = 127;
constexpr double KEYTRACK_DIRECTION_DEFAULT = 0;
constexpr double KEYTRACK_CURVE_DEFAULT = 0;
constexpr double KEYTRACK_LOW_DEFAULT = -0.5;
constexpr double KEYTRACK_HIGH_DEFAULT = 0.5;
constexpr double KEYTRACK_INTENSITY_DEFAULT = 1;

/** The curve's value for a key (MIDI note number), 0..1: 0 at key 0, 1 at 127 bowed by Curve, turned over when Falling. */
inline double keytrackCurve(double key, double curve, bool falling) noexcept {
  const double u = responseCurve(key / KEYTRACK_HIGHEST_KEY, curve, 0, 1);
  return falling ? 1 - u : u;
}

class Keytrack {
 public:
  /** Direction 0 Rising, 1 Falling; Curve −1..1; Low and High −1..1; Intensity 0..1. */
  void setParams(double directionValue, double curveValue, double lowValue, double highValue, double intensityValue) noexcept {
    falling = directionValue >= 0.5;
    curve = clamp(curveValue, -1, 1);
    low = clamp(lowValue, -1, 1);
    high = clamp(highValue, -1, 1);
    intensity = clamp(intensityValue, 0, 1);
  }

  /** A note starts on `key` (MIDI note number); its value holds until the next. */
  void noteOn(double noteKey) noexcept { key = noteKey; }

  /** The curve's value for the held key, 0..1, after the direction. */
  double position() const noexcept { return keytrackCurve(key, curve, falling); }

  /** The output now, −1..1: the curve's value placed between Low and High, times Intensity. */
  double value() const noexcept { return intensity * (low + (high - low) * position()); }

 private:
  bool falling = KEYTRACK_DIRECTION_DEFAULT >= 0.5;
  double curve = KEYTRACK_CURVE_DEFAULT;
  double low = KEYTRACK_LOW_DEFAULT;
  double high = KEYTRACK_HIGH_DEFAULT;
  double intensity = KEYTRACK_INTENSITY_DEFAULT;
  double key = 60;
};

}  // namespace dsp
