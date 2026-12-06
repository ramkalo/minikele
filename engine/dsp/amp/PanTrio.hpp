/**
 * The pan trio: three separate mono pathways, A1, P and A2, each placed on the stereo field on its own.
 *
 * Pan A1 — pathway A1's position, −1 (left) … +1 (right).
 * Pan P  — pathway P's, the same.
 * Pan A2 — pathway A2's, the same.
 *
 * Each pathway is mono and panned with constant power (panGains in util/pan.hpp, cos/sin): the middle puts it on both
 * sides at cos(π/4) ≈ 0.707 (−3 dB), a side puts it all on that side, and it sounds as loud anywhere, moving evenly
 * across the whole travel. Each pan glides over PAN_TRIO_SMOOTH_MS so a jump does not click. PAX Pan drives the three
 * from its window's three lines (P always midway between A1 and A2). No allocation after construction.
 */
#pragma once

#include "../util/math.hpp"
#include "../util/pan.hpp"

namespace dsp {

/** The glide on each pan, in ms. */
constexpr double PAN_TRIO_SMOOTH_MS = 5;

class PanTrio {
 public:
  void prepare(double sampleRate) {
    smoothA1.prepare(sampleRate, PAN_TRIO_SMOOTH_MS);
    smoothP.prepare(sampleRate, PAN_TRIO_SMOOTH_MS);
    smoothA2.prepare(sampleRate, PAN_TRIO_SMOOTH_MS);
    reset();
  }

  /** Jumps the three pans to their targets, with no glide. */
  void reset() noexcept {
    smoothA1.reset(panA1);
    smoothP.reset(panP);
    smoothA2.reset(panA2);
  }

  /** Pan A1, Pan P and Pan A2, each −1..1. Block-rate. */
  void setParams(double panA1, double panP, double panA2) noexcept {
    this->panA1 = clamp(panA1, -1, 1);
    this->panP = clamp(panP, -1, 1);
    this->panA2 = clamp(panA2, -1, 1);
  }

  /**
   * Pans mono pathway a1 into (a1Left, a1Right) by Pan A1, p into (pLeft, pRight) by Pan P and a2 into (a2Left, a2Right)
   * by Pan A2, from offset for n samples. A null input is silence. An input may be one of its own outputs (in place).
   */
  void process(const float* a1, const float* p, const float* a2, float* a1Left, float* a1Right, float* pLeft, float* pRight,
               float* a2Left, float* a2Right, int offset, int n) DSP_NONBLOCKING {
    for (int s = 0; s < n; s++) {
      const PanGains ga1 = panGains(smoothA1.step(panA1));
      const PanGains gp = panGains(smoothP.step(panP));
      const PanGains ga2 = panGains(smoothA2.step(panA2));
      const int i = offset + s;
      const double x1 = a1 ? a1[i] : 0.0, xp = p ? p[i] : 0.0, x2 = a2 ? a2[i] : 0.0;
      a1Left[i] = static_cast<float>(x1 * ga1.l);
      a1Right[i] = static_cast<float>(x1 * ga1.r);
      pLeft[i] = static_cast<float>(xp * gp.l);
      pRight[i] = static_cast<float>(xp * gp.r);
      a2Left[i] = static_cast<float>(x2 * ga2.l);
      a2Right[i] = static_cast<float>(x2 * ga2.r);
    }
  }

 private:
  Smoother smoothA1;
  Smoother smoothP;
  Smoother smoothA2;
  double panA1 = 0;
  double panP = 0;
  double panA2 = 0;
};

}  // namespace dsp
