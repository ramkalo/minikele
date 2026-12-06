/**
 * EQ balance: one bias tilt that leans the whole spectrum from warm/dark to cold/harsh around a fixed split.
 *
 * A one-pole lowpass at EQ_BALANCE_PIVOT_HZ splits the signal into its lows and the rest (in − low, the matching highpass, so the
 * two sum back to the input exactly). Tilt t (dB, ±EQ_BALANCE_TILT_MAX) turns the lows by −t dB and the highs by +t dB:
 *
 *   out = low · 10^(−t/20) + (in − low) · 10^(+t/20)
 *
 * t = 0 is the input untouched; negative is warm/dark (lows up, highs down), positive cold/harsh (highs up, lows down).
 * The tilt glides toward a change (EQ_BALANCE_SMOOTH_MS, a BlockSmoother) and each block ramps its two gains across its
 * samples, so moving it never clicks.
 *
 * Mono: one buffer in, processed in place. A host owns one per side.
 */
#pragma once

#include <cmath>

#include "../util/blockSmoother.hpp"
#include "../util/math.hpp"

namespace dsp {

/** Where the lows are split from the rest, in Hz: the middle of the lean. */
constexpr double EQ_BALANCE_PIVOT_HZ = 1000;
/** The furthest tilt either way, in dB at each end. */
constexpr double EQ_BALANCE_TILT_MAX = 6;
/** How fast the tilt glides to a new setting, in ms. */
constexpr double EQ_BALANCE_SMOOTH_MS = 20;

/** The two gains a tilt (dB) puts on the lows and the highs, as amplitudes. */
inline void eqBalanceGains(double tilt, double& low, double& high) noexcept {
  const double t = tilt < -EQ_BALANCE_TILT_MAX ? -EQ_BALANCE_TILT_MAX : tilt > EQ_BALANCE_TILT_MAX ? EQ_BALANCE_TILT_MAX : tilt;
  low = std::pow(10.0, -t / 20);
  high = std::pow(10.0, t / 20);
}

class EqBalance {
 public:
  void prepare(double sampleRate) {
    const double rate = sampleRate > 0 ? sampleRate : 48000;
    coeff = 1 - std::exp(-2 * PI * EQ_BALANCE_PIVOT_HZ / rate);
    smoother.prepare(rate);
    smoother.setTime(EQ_BALANCE_SMOOTH_MS);
    smoother.reset(target);
    reset();
  }

  /** Clears the filter and lands the tilt on its setting. */
  void reset() noexcept {
    low = 0;
    smoother.reset(target);
    eqBalanceGains(target, lowGain, highGain);
  }

  void setTilt(double tilt) noexcept { target = tilt; }

  void process(float* buf, int offset, int n) DSP_NONBLOCKING {
    if (n <= 0) return;
    double toLow = 0, toHigh = 0;
    eqBalanceGains(smoother.advance(target, n), toLow, toHigh);
    const double stepLow = (toLow - lowGain) / n, stepHigh = (toHigh - highGain) / n;
    double gl = lowGain, gh = highGain, lp = low;
    const double c = coeff;
    for (int s = 0; s < n; s++) {
      gl += stepLow;
      gh += stepHigh;
      const double x = buf[offset + s];
      lp += c * (x - lp);
      buf[offset + s] = static_cast<float>(lp * gl + (x - lp) * gh);
    }
    low = lp;
    lowGain = toLow;
    highGain = toHigh;
  }

 private:
  double coeff = 0;
  double low = 0;
  double target = 0;
  double lowGain = 1;
  double highGain = 1;
  BlockSmoother smoother;
};

}  // namespace dsp
