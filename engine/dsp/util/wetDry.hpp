/**
 * The spatial effects' Mix law (the reverbs, the choruses, the window delay, the rotary speaker): a crossfade whose
 * wet is raised. The dry is at cos(mix · π/2) and the wet at sin(mix · π/2) · WET_BOOST, so the wet comes in louder
 * than the dry goes out: dry and wet add up to more than one past Mix 0 (0.5 puts the dry at √½ ≈ 0.707 and the wet at
 * √½ · WET_BOOST ≈ 1.414). 0 is the dry untouched, 1 the wet alone at WET_BOOST.
 */
#pragma once

#include <cmath>

#include "math.hpp"

namespace dsp {

/** How much louder the wet is than an equal-power crossfade would make it: 2 (+6 dB). */
constexpr double WET_BOOST = 2;

struct WetDryGains {
  double dry, wet;
};

/** The dry and wet gains of a mix 0 (dry) … 1 (wet): dry cos, wet sin · WET_BOOST; the ends are exact. */
inline WetDryGains wetDryGains(double mix) noexcept {
  const double m = clamp(mix, 0, 1);
  if (m >= 1) return {0, WET_BOOST};
  const double a = m * (PI / 2);
  return {std::cos(a), std::sin(a) * WET_BOOST};
}

}  // namespace dsp
