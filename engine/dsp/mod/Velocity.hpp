/**
 * Velocity: the velocity a note was played at as a modulation source (the mod mode source "VEL"), set at note-on and
 * held for the note. Several can run at once, each with its own curve, so each target can answer velocity its own way.
 *
 * The curve gives the output −1..1 for each velocity in two halves that meet at the split point, where it is 0:
 *   Split   a MIDI velocity 1..127; s = Split / 127.
 *   Piano   the output at the softest note (velocity 0), −1..1; Piano Curve (−1..1) bends the half below the split.
 *   Forte   the output at the hardest note (velocity 1), −1..1; Forte Curve (−1..1) bends the half from the split up.
 *     v < s:  responseCurve(v / s, Piano Curve, Piano, 0)
 *     v ≥ s:  responseCurve((v − s) / (1 − s), Forte Curve, 0, Forte)   (Forte itself when s = 1)
 * So Piano +1 and Forte 0 send more for gentle notes and nothing for hard ones.
 *
 * Pure state and arithmetic; nothing allocates.
 */
#pragma once

#include "../util/math.hpp"
#include "../util/responseCurve.hpp"

namespace dsp {

constexpr double VELOCITY_SPLIT_DEFAULT = 64;
constexpr double VELOCITY_PIANO_DEFAULT = -1;
constexpr double VELOCITY_PIANO_CURVE_DEFAULT = 0;
constexpr double VELOCITY_FORTE_DEFAULT = 1;
constexpr double VELOCITY_FORTE_CURVE_DEFAULT = 0;

/** The curve's output −1..1 for a velocity 0..1: Split a MIDI velocity 1..127, the levels −1..1, the curves −1..1. */
inline double velocityCurve(double velocity, double split, double piano, double pianoCurve, double forte, double forteCurve) noexcept {
  const double v = clamp(velocity, 0, 1), s = clamp(split, 1, 127) / 127;
  if (v < s) return responseCurve(v / s, pianoCurve, clamp(piano, -1, 1), 0);
  if (s >= 1) return clamp(forte, -1, 1);
  return responseCurve((v - s) / (1 - s), forteCurve, 0, clamp(forte, -1, 1));
}

class VelocitySource {
 public:
  /** Split a MIDI velocity 1..127; Piano and Forte −1..1; their curves −1..1. */
  void setParams(double splitValue, double pianoValue, double pianoCurveValue, double forteValue, double forteCurveValue) noexcept {
    split = clamp(splitValue, 1, 127);
    piano = clamp(pianoValue, -1, 1);
    pianoCurve = clamp(pianoCurveValue, -1, 1);
    forte = clamp(forteValue, -1, 1);
    forteCurve = clamp(forteCurveValue, -1, 1);
  }

  /** A note starts at `noteVelocity` (0..1); its value holds until the next. */
  void noteOn(double noteVelocity) noexcept { velocity = clamp(noteVelocity, 0, 1); }

  /** The output now, −1..1: the held velocity through the curve. */
  double value() const noexcept { return velocityCurve(velocity, split, piano, pianoCurve, forte, forteCurve); }

 private:
  double split = VELOCITY_SPLIT_DEFAULT;
  double piano = VELOCITY_PIANO_DEFAULT;
  double pianoCurve = VELOCITY_PIANO_CURVE_DEFAULT;
  double forte = VELOCITY_FORTE_DEFAULT;
  double forteCurve = VELOCITY_FORTE_CURVE_DEFAULT;
  double velocity = 1;
};

}  // namespace dsp
