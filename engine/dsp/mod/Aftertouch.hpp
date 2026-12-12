/**
 * Aftertouch: how hard a held key is pressed, as a modulation source (the mod mode source "AT"), the way Velocity is
 * (mod/Velocity.hpp) but moving while the note is held. Several can run at once, each with its own curve,
 * so each target can answer pressure its own way.
 *
 *   Type        which messages it listens to: Channel (channel pressure, one value for every voice), Poly (polyphonic
 *               key pressure, each note its own) or Both (whichever arrives).
 *   The curve   the mod amount −1..1 for each pressure: Low is its value with no pressure, High at full pressure,
 *               and Bend bows it between them (util/responseCurve.hpp), as Key Tracking's and Velocity's:
 *                 u = responseCurve(pressure / 127, Bend, Low, High)
 *   Smoothing   a one-pole glide of u toward the latest pressure (util/blockSmoother.hpp), 0..AFTERTOUCH_SMOOTHING_MAX
 *               ms, so a coarse controller does not step.
 *   Intensity   scales the whole output toward 0: out = Intensity · smoothed u.
 *
 * Each voice owns one per Aftertouch block. Call prepare(sampleRate), setParams on param changes, noteOn() at each note
 * start (no pressure yet), press(raw) for each pressure message it accepts, and advance(n) once per block for the
 * value. Nothing allocates.
 */
#pragma once

#include "../util/blockSmoother.hpp"
#include "../util/math.hpp"
#include "../util/responseCurve.hpp"

namespace dsp {

constexpr int AFTERTOUCH_CHANNEL = 0;
constexpr int AFTERTOUCH_POLY = 1;
constexpr int AFTERTOUCH_BOTH = 2;
constexpr const char* AFTERTOUCH_TYPE_LABELS[] = {"Channel", "Poly", "Both"};
constexpr double AFTERTOUCH_TYPE_DEFAULT = AFTERTOUCH_CHANNEL;
constexpr double AFTERTOUCH_LOW_DEFAULT = -0.5;
constexpr double AFTERTOUCH_HIGH_DEFAULT = 0.5;
constexpr double AFTERTOUCH_BEND_DEFAULT = 0;
constexpr double AFTERTOUCH_SMOOTHING_MAX = 500;
constexpr double AFTERTOUCH_SMOOTHING_DEFAULT = 20;
constexpr double AFTERTOUCH_INTENSITY_DEFAULT = 1;

class AftertouchSource {
 public:
  void prepare(double sampleRate) noexcept {
    smoother.prepare(sampleRate);
    smoother.reset(target);
  }

  /** type 0..2 (rounded), Low and High (the curve's ends) −1..1, Bend −1..1, Smoothing ms, Intensity 0..1. */
  void setParams(double typeValue, double lowValue, double highValue, double bendValue, double smoothingMs, double intensityValue) noexcept {
    type = static_cast<int>(clamp(roundHalfUp(typeValue), 0, 2));
    low = clamp(lowValue, -1, 1);
    high = clamp(highValue, -1, 1);
    bend = clamp(bendValue, -1, 1);
    intensity = clamp(intensityValue, 0, 1);
    smoother.setTime(clamp(smoothingMs, 0, AFTERTOUCH_SMOOTHING_MAX));
    target = responseCurve(pressure, bend, low, high);
  }

  /** Whether it listens to channel pressure (poly false) or poly key pressure (poly true). */
  bool accepts(bool poly) const noexcept { return type == AFTERTOUCH_BOTH || (type == AFTERTOUCH_POLY) == poly; }

  /** A pressure message (0..127): the curve's value for it becomes the target the value glides to. */
  void press(double raw) noexcept {
    pressure = clamp(raw / 127, 0, 1);
    target = responseCurve(pressure, bend, low, high);
  }

  /** A new note: no pressure yet, so the value starts at the curve's Low at once. */
  void noteOn() noexcept {
    pressure = 0;
    target = responseCurve(0, bend, low, high);
    smoother.reset(target);
  }

  /** Steps a block of n samples and returns the output, −1..1: the smoothed curve value scaled by Intensity. */
  double advance(int n) DSP_NONBLOCKING { return intensity * smoother.advance(target, n); }

  /** The curve's value for the latest pressure, −1..1, before smoothing and Intensity. */
  double curve() const noexcept { return target; }

 private:
  BlockSmoother smoother;
  int type = AFTERTOUCH_CHANNEL;
  double low = AFTERTOUCH_LOW_DEFAULT;
  double high = AFTERTOUCH_HIGH_DEFAULT;
  double bend = AFTERTOUCH_BEND_DEFAULT;
  double intensity = AFTERTOUCH_INTENSITY_DEFAULT;
  double pressure = 0;
  double target = 0;
};

}  // namespace dsp
