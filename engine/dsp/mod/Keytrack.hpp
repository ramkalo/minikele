/**
 * Key tracking: the key a note was played on as a modulation source (the mod mode source "KEY"), set at note-on and held
 * for the note. It follows the key, not the pitch: glide and pitch bend never move it.
 *
 * A curve across the whole keyboard (util/responseCurve.hpp), times Intensity:
 *
 *   out = Intensity · responseCurve(key / 127, Bend, Low, High)
 *
 * Low (−1..1) is the lowest key's value, High (−1..1) the highest's, and Bend bows the curve between them (0 straight,
 * −1 rises fast and levels off, +1 starts slow and rises late). Low above High falls toward the top of the keyboard.
 * Pure state and arithmetic; nothing allocates.
 */
#pragma once

#include "../util/math.hpp"
#include "../util/responseCurve.hpp"

namespace dsp {

constexpr double KEYTRACK_HIGHEST_KEY = 127;
constexpr double KEYTRACK_LOW_DEFAULT = -0.5;
constexpr double KEYTRACK_HIGH_DEFAULT = 0.5;
constexpr double KEYTRACK_BEND_DEFAULT = 0;
constexpr double KEYTRACK_INTENSITY_DEFAULT = 1;

/** The curve's value for a key (MIDI note number): Low at key 0, High at 127, bowed by Bend. */
inline double keytrackCurve(double key, double bend, double low, double high) noexcept {
  return responseCurve(key / KEYTRACK_HIGHEST_KEY, bend, low, high);
}

class Keytrack {
 public:
  /** Low and High −1..1; Bend −1..1; Intensity 0..1. */
  void setParams(double lowValue, double highValue, double bendValue, double intensityValue) noexcept {
    low = clamp(lowValue, -1, 1);
    high = clamp(highValue, -1, 1);
    bend = clamp(bendValue, -1, 1);
    intensity = clamp(intensityValue, 0, 1);
  }

  /** A note starts on `key` (MIDI note number); its value holds until the next. */
  void noteOn(double noteKey) noexcept { key = noteKey; }

  /** The output now, −1..1: the held key through the curve, times Intensity. */
  double value() const noexcept { return intensity * keytrackCurve(key, bend, low, high); }

 private:
  double low = KEYTRACK_LOW_DEFAULT;
  double high = KEYTRACK_HIGH_DEFAULT;
  double bend = KEYTRACK_BEND_DEFAULT;
  double intensity = KEYTRACK_INTENSITY_DEFAULT;
  double key = 60;
};

}  // namespace dsp
