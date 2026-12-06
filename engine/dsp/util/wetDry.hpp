/**
 * The spatial effects' Mix law (the reverbs, the choruses, the window delay, the rotary speaker): an equal-power
 * crossfade. The dry is at cos(mix · π/2) and the wet at sin(mix · π/2), so their powers add to one at every mix: the
 * wet, never in phase with the dry, sums with it to about the same level all the way across, with no dip in the
 * middle (0.5 puts both at √½ ≈ 0.707). 0 is the dry untouched, 1 the wet alone.
 */
#pragma once

#include <cmath>

#include "math.hpp"

namespace dsp {

struct WetDryGains {
  double dry, wet;
};

/** The equal-power dry and wet gains of a mix 0 (dry) … 1 (wet); the ends are exact. */
inline WetDryGains wetDryGains(double mix) noexcept {
  const double m = clamp(mix, 0, 1);
  if (m >= 1) return {0, 1};
  const double a = m * (PI / 2);
  return {std::cos(a), std::sin(a)};
}

}  // namespace dsp
