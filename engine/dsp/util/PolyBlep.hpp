/**
 * The two-sample polyBLEP: what to add around a step in a signal so the step is band-limited instead of a hard jump.
 *
 * A step of height h (the value just after minus the value just before) lands `before` of a sample after sample i,
 * 0 < before ≤ 1. Sample i (written before the step) takes h × polyBlepBefore(before); sample i + 1 (the first after
 * it) takes h × polyBlepAfter(before). The residual is the integral of a two-sample triangle kernel minus the hard
 * step: (x + 1)² / 2 for x in −1..0 and −(1 − x)² / 2 for x in 0..1, x the time from the step in samples. It removes
 * most of the aliasing a jump makes; a corner in a wave's slope (a BLAMP's case) is not corrected.
 */
#pragma once

namespace dsp {

/** Sample i's share of a step that lands `before` (0..1] of a sample after it. */
inline double polyBlepBefore(double before) noexcept {
  const double x = 1 - before;
  return x * x * 0.5;
}

/** Sample i + 1's share of a step that landed `before` (0..1] of a sample after sample i. */
inline double polyBlepAfter(double before) noexcept { return -before * before * 0.5; }

}  // namespace dsp
