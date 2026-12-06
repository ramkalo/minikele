/**
 * The pan pair: two separate mono pathways, A and B, each placed on the stereo field on its own.
 *
 * Pan A — pathway A's position, −1 (left) … +1 (right).
 * Pan B — pathway B's, the same.
 *
 * Each pathway is mono and panned with constant power (panGains in util/pan.hpp, cos/sin): the middle puts it on both
 * sides at cos(π/4) ≈ 0.707 (−3 dB), a side puts it all on that side, and it sounds as loud anywhere, moving evenly
 * across the whole travel. Each pan glides over PAN_PAIR_SMOOTH_MS so a jump does not click. The Pan Pad drives the two
 * from its window's two lines. No allocation after construction.
 */
#pragma once

#include "../util/math.hpp"
#include "../util/pan.hpp"

namespace dsp {

/** The glide on each pan, in ms. */
constexpr double PAN_PAIR_SMOOTH_MS = 5;

class PanPair {
 public:
  void prepare(double sampleRate) {
    smoothA.prepare(sampleRate, PAN_PAIR_SMOOTH_MS);
    smoothB.prepare(sampleRate, PAN_PAIR_SMOOTH_MS);
    reset();
  }

  /** Jumps both pans to their targets, with no glide. */
  void reset() noexcept {
    smoothA.reset(panA);
    smoothB.reset(panB);
  }

  /** Pan A and Pan B, each −1..1. Block-rate. */
  void setParams(double panA, double panB) noexcept {
    this->panA = clamp(panA, -1, 1);
    this->panB = clamp(panB, -1, 1);
  }

  /**
   * Pans mono pathway a into (aLeft, aRight) by Pan A and b into (bLeft, bRight) by Pan B, from offset for n samples.
   * A null input is silence. An input may be one of its own outputs (in place).
   */
  void process(const float* a, const float* b, float* aLeft, float* aRight, float* bLeft, float* bRight, int offset, int n) DSP_NONBLOCKING {
    for (int s = 0; s < n; s++) {
      const PanGains ga = panGains(smoothA.step(panA));
      const PanGains gb = panGains(smoothB.step(panB));
      const int i = offset + s;
      const double xa = a ? a[i] : 0.0, xb = b ? b[i] : 0.0;
      aLeft[i] = static_cast<float>(xa * ga.l);
      aRight[i] = static_cast<float>(xa * ga.r);
      bLeft[i] = static_cast<float>(xb * gb.l);
      bRight[i] = static_cast<float>(xb * gb.r);
    }
  }

 private:
  Smoother smoothA;
  Smoother smoothB;
  double panA = 0;
  double panB = 0;
};

}  // namespace dsp
