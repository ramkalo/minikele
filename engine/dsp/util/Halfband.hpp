/**
 * 2× oversampling: a Blackman-windowed half-band FIR, an upsampler and a decimator on it. A module that bends the signal
 * runs the bend between the two, so what it adds above the audible range is filtered off instead of folding back.
 * Up and down through N taps delays by (N − 1) / 2 samples at the lower rate.
 */
#pragma once

#include <algorithm>
#include <cmath>

#include "math.hpp"

namespace dsp {

/** A Blackman-windowed half-band low-pass, normalised to unity DC gain. */
template <int N>
struct Halfband {
  double h[N] = {};
  Halfband() noexcept {
    const double mid = (N - 1) / 2.0;
    double sum = 0;
    for (int i = 0; i < N; i++) {
      const double t = i - mid;
      const double sinc = t == 0 ? 1 : std::sin(PI * 0.5 * t) / (PI * 0.5 * t);
      const double w = 0.42 - 0.5 * std::cos((2 * PI * i) / (N - 1)) + 0.08 * std::cos((4 * PI * i) / (N - 1));
      h[i] = sinc * w;
      sum += h[i];
    }
    for (int i = 0; i < N; i++) h[i] /= sum;
  }
};

/** One 2× upsampler: one sample in, two out (zero-stuffed through the half-band, two polyphase branches). */
template <int N>
struct Up2 {
  double hist[N] = {};
  int pos = 0;
  void reset() noexcept {
    std::fill(std::begin(hist), std::end(hist), 0.0);
    pos = 0;
  }
  void tick(const Halfband<N>& f, double x, double& y0, double& y1) noexcept {
    hist[pos] = x;
    double u0 = 0;
    double u1 = 0;
    for (int k = 0, p = pos; 2 * k < N; k++, p = p == 0 ? N - 1 : p - 1) {
      u0 += f.h[2 * k] * hist[p];
      if (2 * k + 1 < N) u1 += f.h[2 * k + 1] * hist[p];
    }
    pos = pos + 1 == N ? 0 : pos + 1;
    y0 = 2 * u0;
    y1 = 2 * u1;
  }
};

/** One 2× decimator: two samples in, one out (filtered after the first of the pair). */
template <int N>
struct Down2 {
  double hist[N] = {};
  int pos = 0;
  void reset() noexcept {
    std::fill(std::begin(hist), std::end(hist), 0.0);
    pos = 0;
  }
  double tick(const Halfband<N>& f, double x0, double x1) noexcept {
    hist[pos] = x0;
    double y = 0;
    for (int k = 0, p = pos; k < N; k++, p = p == 0 ? N - 1 : p - 1) y += f.h[k] * hist[p];
    pos = pos + 1 == N ? 0 : pos + 1;
    hist[pos] = x1;
    pos = pos + 1 == N ? 0 : pos + 1;
    return y;
  }
};

}  // namespace dsp
