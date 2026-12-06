/**
 * The LFO's shared arithmetic: the wave a Shape value draws, how the Polarity Window and Intensity place it, how far
 * Rate and Attack reach, and which division of the beat a synced rate snaps to. The engine runs on these, and the UI
 * (library/ui/lfo-pad.js) draws its wave from a JavaScript copy of the same arithmetic, held to this file by a parity
 * test (src/shared/lfo-pad-parity.test.js), so the picture is the LFO.
 */
#pragma once

#include <cmath>
#include <limits>

#include "../util/math.hpp"

namespace dsp {

/** The slowest and fastest rate, in Hz (exponential between). */
constexpr double LFO_RATE_MIN = 0.01;
constexpr double LFO_RATE_MAX = 20;
/** The shortest and longest fade-in after a note-on, in seconds (a cube taper between). At the shortest it is instant. */
constexpr double LFO_ATTACK_MIN = 0.001;
constexpr double LFO_ATTACK_MAX = 20;
/** How long Intensity and the window's two lines glide to a new value (one-pole time constant, ms). */
constexpr double LFO_GLIDE_MS = 10;

/** The waves along Shape 0..1, evenly spaced; each neighbouring pair morphs into the next. */
constexpr const char* LFO_SHAPE_ANCHORS[] = {"Sine", "Triangle", "Saw up", "Square"};

struct LfoDivision {
  double beats;
  const char* label;
};

/** The divisions of a beat a synced cycle may last, in beats, shortest first, with their names. */
constexpr LfoDivision LFO_DIVISIONS[] = {
    {1.0 / 8, "1/32"},   {1.0 / 6, "1/16T"}, {1.0 / 4, "1/16"}, {1.0 / 3, "1/8T"},  {3.0 / 8, "1/16·"},  {1.0 / 2, "1/8"},
    {2.0 / 3, "1/4T"},   {3.0 / 4, "1/8·"},  {1, "1/4"},        {4.0 / 3, "1/2T"},  {3.0 / 2, "1/4·"},   {2, "1/2"},
    {3, "1/2·"},         {4, "1 bar"},       {8, "2 bars"},     {16, "4 bars"},     {32, "8 bars"},
};
constexpr int LFO_DIVISION_COUNT = sizeof(LFO_DIVISIONS) / sizeof(LFO_DIVISIONS[0]);

namespace lfo_detail {

inline double wrap(double phase) noexcept { return phase - std::floor(phase); }

/** A 0..1 position on an exponential range. */
inline double expRange(double t, double lo, double hi) noexcept { return lo * std::pow(hi / lo, clamp(t, 0, 1)); }

/** A triangle peaking at `peak` (0..1 of the cycle): peak 1 is a rising saw, 0.5 a triangle, 0 a falling saw. 0..1. */
inline double skewed(double phase, double peak) noexcept {
  if (phase < peak) return phase / peak;
  return peak >= 1 ? 1 : (1 - phase) / (1 - peak);
}
inline double sine(double phase) noexcept { return 0.5 - 0.5 * std::cos(2 * PI * phase); }
/** A square, low for the first half of the cycle and high for the second, so it jumps down where a rising saw does. */
inline double square(double phase) noexcept { return phase < 0.5 ? 0 : 1; }

}  // namespace lfo_detail

/** Rate in Hz at a 0..1 path value (the manifest's exp taper). */
inline double lfoRateHz(double t) noexcept { return lfo_detail::expRange(t, LFO_RATE_MIN, LFO_RATE_MAX); }
/** Attack in seconds at a 0..1 path value (the manifest's cube taper: a tenth of the way is 20 ms, half is 2.5 s). */
inline double lfoAttackSeconds(double t) noexcept {
  const double c = clamp(t, 0, 1);
  return LFO_ATTACK_MIN + (LFO_ATTACK_MAX - LFO_ATTACK_MIN) * c * c * c;
}

/**
 * The wave at a Shape (0..1) and a phase (0..1 of the cycle), unipolar 0..1. Shape is cut into three even stretches
 * between LFO_SHAPE_ANCHORS: Sine → Triangle crossfades; Triangle → Saw up moves the peak of one skewed triangle from
 * the middle of the cycle to its end; Saw up → Square crossfades. Every wave starts its cycle at its low point, so
 * neighbours line up.
 */
inline double lfoWave(double shape, double phase) noexcept {
  using namespace lfo_detail;
  const double s = clamp(shape, 0, 1) * 3, p = wrap(phase);
  const int seg = s >= 3 ? 2 : static_cast<int>(std::floor(s));
  const double t = s - seg;
  switch (seg) {
    case 0: return sine(p) * (1 - t) + skewed(p, 0.5) * t;
    case 1: return skewed(p, 0.5 + 0.5 * t);
    default: return skewed(p, 1) * (1 - t) + square(p) * t;
  }
}

/**
 * The output (−1..1, i.e. −100..+100) for a unipolar wave value `u`, an Intensity (0..1) and the Polarity Window's two
 * lines (Low and High, −1..1), faded in by `gain` (0..1). The wave's 0 lands on Low and its 1 on High, and Intensity
 * scales the whole output toward 0: a window of −25..+50 sends −25..+50 at 100% and −12.5..+25 at 50%, and Intensity 0
 * is no modulation. The fade grows the swing out of the window's middle, so a note starts at intensity · (low + high) / 2.
 */
inline double lfoOutput(double u, double intensity, double low, double high, double gain = 1) noexcept {
  const double lo = clamp(low, -1, 1), hi = clamp(high, -1, 1);
  return clamp(intensity, 0, 1) * ((lo + hi) / 2 + gain * (hi - lo) * (u - 0.5));
}

/**
 * A 100-unit Polarity Window (0..1) as the Aftertouch, Wheel and Voice Values sources read it: a unipolar `u` placed
 * from −100..0 (window 0) through −50..+50 (0.5) to 0..+100 (1), out = window − 0.5 + (u − 0.5) — lfoOutput at full
 * Intensity with its two lines a window apart.
 */
inline double windowOutput(double u, double window) noexcept {
  const double w = clamp(window, 0, 1);
  return lfoOutput(u, 1, w - 1, w);
}

/** The division nearest a rate at a tempo, by ratio, as an index into LFO_DIVISIONS. */
inline int syncedLfoDivision(double hz, double bpm) noexcept {
  const double beat = 60 / (bpm > 1 ? bpm : 1);
  const double want = -std::log(hz > LFO_RATE_MIN ? hz : LFO_RATE_MIN);
  int best = 0;
  double nearest = std::numeric_limits<double>::infinity();
  for (int i = 0; i < LFO_DIVISION_COUNT; i++) {
    const double d = std::fabs(std::log(LFO_DIVISIONS[i].beats * beat) - want);
    if (d < nearest) { nearest = d; best = i; }
  }
  return best;
}

/** The rate in Hz: free, or with Sync on one cycle per the nearest division of the beat. */
inline double lfoCycleHz(double hz, double sync, double bpm) noexcept {
  const double free = clamp(hz, LFO_RATE_MIN, LFO_RATE_MAX);
  if (sync < 0.5) return free;
  return 1 / (LFO_DIVISIONS[syncedLfoDivision(free, bpm)].beats * (60 / (bpm > 1 ? bpm : 1)));
}

}  // namespace dsp
