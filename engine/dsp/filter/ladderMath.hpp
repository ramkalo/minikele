/**
 * The colorful filter's numbers (LadderFilter.hpp): how Resonance and Drive set it, and its response to a quiet signal.
 *
 * It is a 4-pole ladder lowpass into three peaking resonators, in a row, at the cutoff, an octave below and two below.
 *
 *   ladder     1 / ((1 + s)^4 + k), s = j·f/cutoff: its feedback k lifts the cutoff and pushes everything under it down, by
 *              1 / (1 + k) at the bottom
 *   resonator  1 + G · (s/Q) / (s² + s/Q + 1), s = j·f/its own frequency: 1 + G at its frequency, 1 away from it
 *
 * Resonance sets the height of all three spikes at once. The main one's target rises, in dB, with the square root of
 * Resonance from the ladder's own level at the cutoff with no feedback to its level at full; each lower one's target is
 * SPIKE_STEP_DB under the one above it. A resonator makes up only what the ladder leaves short of its target there, so at
 * full Resonance the main spike is the ladder's alone, and at 0 there is no resonator at all.
 *
 * The UI draws the response with a JavaScript copy of these functions, held to them by a parity test.
 */
#pragma once

#include <cmath>

#include "../util/math.hpp"

namespace dsp {

/** The ladder's feedback at full Resonance: it would oscillate by itself at 4. */
constexpr double LADDER_K_MAX = 3.9;

/** The spikes: the first at the cutoff, each next an octave lower. */
constexpr int SPIKES = 3;
/** How far each spike stands under the one above it in frequency, in dB. */
constexpr double SPIKE_STEP_DB = 4;
/** Each resonator's Q: how narrow a spike is. */
constexpr double SPIKE_Q = 12;

/** The gain at full Drive, as an amplitude: 16×, +24 dB. */
constexpr double LADDER_DRIVE_MAX = 16;
/** The amplitude whose level Drive leaves alone (ladderDriveMakeup). */
constexpr double LADDER_DRIVE_REFERENCE = 0.5;

struct LadderState {
  /** The ladder's feedback, 0..LADDER_K_MAX. */
  double k = 0;
  /** Each resonator's gain above unity, from the cutoff down. */
  double spike[SPIKES] = {};
};

/** The ladder's gain at `w` times its cutoff. */
inline double ladderGain(double w, double k) noexcept {
  // (1 + jw)^4 = (1 − 6w² + w⁴) + j·4w(1 − w²)
  const double re = 1 - 6 * w * w + w * w * w * w + k;
  const double im = 4 * w * (1 - w * w);
  return 1 / std::sqrt(re * re + im * im);
}

/** The filter's setting at a resonance (0..1). */
inline void ladderInto(double resonance, LadderState& out) noexcept {
  const double r = clamp(resonance, 0, 1);
  out.k = LADDER_K_MAX * r;
  const double low = std::log(ladderGain(1, 0));
  const double high = std::log(ladderGain(1, LADDER_K_MAX));
  const double top = low + (high - low) * std::sqrt(r);
  const double step = SPIKE_STEP_DB * std::log(10.0) / 20;
  double w = 1;
  for (int i = 0; i < SPIKES; i++, w *= 0.5) {
    const double gain = std::exp(top - step * i) / ladderGain(w, out.k) - 1;
    // A hair over 0 is rounding, where the ladder is exactly at its target.
    out.spike[i] = gain > 1e-9 ? gain : 0;
  }
}

/** The gain a Drive (0..1) puts into both saturations, as an amplitude: 1 to LADDER_DRIVE_MAX, even steps in dB. */
inline double ladderDriveGain(double drive) noexcept { return std::pow(LADDER_DRIVE_MAX, clamp(drive, 0, 1)); }

/**
 * The gain after the saturations that keeps the level as Drive rises: a signal of amplitude LADDER_DRIVE_REFERENCE through both
 * (each tanh(drive · x) / drive) comes out as loud at any drive as at drive 1, where this is 1.
 */
inline double ladderDriveMakeup(double drive) noexcept {
  const double undriven = std::tanh(std::tanh(LADDER_DRIVE_REFERENCE));
  return drive * undriven / std::tanh(std::tanh(drive * LADDER_DRIVE_REFERENCE));
}

}  // namespace dsp
