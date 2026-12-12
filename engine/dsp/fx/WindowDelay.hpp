/**
 * The window delay: a ping-pong delay whose two sides are a movable,
 * resizable window on the stereo field rather than hard left and right.
 *
 * The input, summed to mono, enters line A. Line A's echo lands on the ping
 * edge of the window and feeds line B; line B's echo lands on the pong edge
 * and feeds line A back. So the first echo is on the ping edge after Time,
 * the second on the pong edge after twice Time, and so on, every pass
 * Feedback quieter. Line A is two lines: the input's (A in) and B's feedback
 * (A back); the ping is the sum of their taps.
 *
 * Direction — how the echoes play (DIRECTION_LABELS):
 *   Forward   both A lines read forward: the echoes as played.
 *   Reverse   A in read backwards: the first echo is the input reversed, and
 *             every later echo a copy of it, so all of them play backwards.
 *   Alternate A back read backwards: a round (ping and pong) forward, the
 *             next reversed, the next forward again, and so on.
 * A line read backwards plays each Time-long stretch of it back to front
 * (reverseTap): two grains half a Time apart, each sweeping its delay from 0
 * to twice Time, under sin² windows that always sum to 1, so it clicks
 * nowhere and is Time late on average, as the forward tap is. A change of
 * Direction crossfades each A line between its two readings over PAN_GLIDE_MS.
 *
 * Time     — DELAY_MIN_S..DELAY_MAX_S seconds, free; with Sync on it snaps
 *            to the nearest division of the sequencer's beat.
 * Feedback — how much of an echo returns, up to FEEDBACK_MAX.
 * Center   — −1..1, where the window sits on the field.
 * Width    — 0..1, how much of the field it spans (1: from −1 to +1 around
 *            0); each edge is clamped to the field on its own.
 * Side     — which edge the first echo lands on: Left or Right.
 * Mix      — wet/dry, passed to process(), a crossfade with the wet raised by
 *            WET_BOOST (util/wetDry.hpp).
 *
 * The lines are allocated in prepare() (B for DELAY_MAX_S; the two A lines
 * for twice that, which a backwards reading reaches) and never resized.
 * The read tap glides to a new time so a change swoops rather than clicks,
 * and the four pan gains glide over PAN_GLIDE_MS, so moving the window or
 * flipping the side sweeps. The setters are block-rate and look only at what
 * changed.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "../util/math.hpp"
#include "../util/wetDry.hpp"
#include "windowDelayMath.hpp"

namespace dsp {

class WindowDelay {
 public:
  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    const std::size_t length = static_cast<std::size_t>(std::ceil(DELAY_MAX_S * sampleRate)) + 4;
    const std::size_t twice = static_cast<std::size_t>(std::ceil(2 * DELAY_MAX_S * sampleRate)) + 4;
    lineIn.assign(twice, 0.0f);
    lineBack.assign(twice, 0.0f);
    lineB.assign(length, 0.0f);
    panCoef = 1 - std::exp(-1 / ((PAN_GLIDE_MS / 1000) * sampleRate));
    lastTime = -1;
    lastSync = -1;
    lastTempo = -1;
    lastFeedback = -1;
    lastCenter = std::numeric_limits<double>::quiet_NaN();
    lastWidth = std::numeric_limits<double>::quiet_NaN();
    lastSide = -1;
    reverseIn = reverseBack = 0;
    reverseInTarget = reverseBackTarget = 0;
    fresh = true;
    reset();
  }

  void reset() noexcept {
    std::fill(lineIn.begin(), lineIn.end(), 0.0f);
    std::fill(lineBack.begin(), lineBack.end(), 0.0f);
    std::fill(lineB.begin(), lineB.end(), 0.0f);
    w = 0;
    wb = 0;
    grain = 0;
    len = target;
    std::copy(std::begin(panTarget), std::end(panTarget), std::begin(pan));
    reverseIn = reverseInTarget;
    reverseBack = reverseBackTarget;
  }

  /** The settings, block-rate. `tempo` is the host's BPM, for Sync; `direction` one of DIRECTION_LABELS (0 Forward, 1 Reverse, 2 Alternate). */
  void setParams(double time, double sync, double feedback, double center, double width, double side, double tempo,
                 double direction = DIRECTION_FORWARD) noexcept {
    const int synced = sync >= 0.5 ? 1 : 0;
    if (time != lastTime || synced != lastSync || (synced == 1 && tempo != lastTempo)) {
      lastTime = time;
      lastSync = synced;
      lastTempo = tempo;
      const double most = static_cast<double>(lineB.size()) - 4;
      const double samples = echoSeconds(time, synced, tempo) * sampleRate;
      target = samples < 1 ? 1 : samples > most ? most : samples;
    }
    if (feedback != lastFeedback) {
      lastFeedback = feedback;
      const double f = feedback < 0 ? 0 : feedback > 1 ? 1 : feedback;
      gain = f * FEEDBACK_MAX;
    }
    const int s = side >= 0.5 ? 1 : 0;
    if (center != lastCenter || width != lastWidth || s != lastSide) {
      lastCenter = center;
      lastWidth = width;
      lastSide = s;
      const WindowEdges edges = windowEdges(center, width, s);
      const PanGains a = panGains(edges.ping);
      const PanGains b = panGains(edges.pong);
      panTarget[0] = static_cast<float>(a.l);
      panTarget[1] = static_cast<float>(a.r);
      panTarget[2] = static_cast<float>(b.l);
      panTarget[3] = static_cast<float>(b.r);
    }
    const int d = direction >= 1.5 ? DIRECTION_ALTERNATE : direction >= 0.5 ? DIRECTION_REVERSE : DIRECTION_FORWARD;
    reverseInTarget = d == DIRECTION_REVERSE ? 1 : 0;
    reverseBackTarget = d == DIRECTION_ALTERNATE ? 1 : 0;
    if (fresh) {
      fresh = false;
      len = target;
      std::copy(std::begin(panTarget), std::end(panTarget), std::begin(pan));
      reverseIn = reverseInTarget;
      reverseBack = reverseBackTarget;
    }
  }

  /** In-place, stereo. `mix` is 0 (dry) to 1 (wet). */
  void process(float* left, float* right, int offset, int n, double mix) DSP_NONBLOCKING {
    const WetDryGains xfade = wetDryGains(mix);
    const double wet = xfade.wet;
    const double dry = xfade.dry;
    const double g = gain;
    float* in = lineIn.data();
    float* back = lineBack.data();
    float* b = lineB.data();
    const int sizeA = static_cast<int>(lineIn.size());
    const int size = static_cast<int>(lineB.size());
    const double k = panCoef;
    const float* tp = panTarget;
    double pingL = pan[0];
    double pingR = pan[1];
    double pongL = pan[2];
    double pongR = pan[3];
    int wi = w;
    int wbi = wb;
    double l = len;
    double ph = grain;
    double rIn = reverseIn;
    double rBack = reverseBack;
    const double rInTo = reverseInTarget;
    const double rBackTo = reverseBackTarget;
    const double d = (target - l) / n;
    const double step = d > SLEW ? SLEW : d < -SLEW ? -SLEW : d;

    for (int i = 0; i < n; i++) {
      const double xL = left[offset + i];
      const double xR = right[offset + i];
      l += step;
      pingL += k * (tp[0] - pingL);
      pingR += k * (tp[1] - pingR);
      pongL += k * (tp[2] - pongL);
      pongR += k * (tp[3] - pongR);

      rIn += k * (rInTo - rIn);
      rBack += k * (rBackTo - rBack);

      // The grains' phase, shared by both A lines: 0..l, one sample a sample.
      ph += 1;
      if (ph >= l) ph = ph - l < l ? ph - l : 0;

      double yIn = tap(in, sizeA, wi, l);
      double yBack = tap(back, sizeA, wi, l);
      if (rIn > REVERSE_FLOOR || rBack > REVERSE_FLOOR) {
        const double s = std::sin(PI * ph / l);
        const double win = s * s;
        const double ph2 = ph + l * 0.5 >= l ? ph - l * 0.5 : ph + l * 0.5;
        if (rIn > REVERSE_FLOOR) yIn += rIn * (reverseTap(in, sizeA, wi, ph, ph2, win) - yIn);
        if (rBack > REVERSE_FLOOR) yBack += rBack * (reverseTap(back, sizeA, wi, ph, ph2, win) - yBack);
      }
      const double yA = yIn + yBack;
      const double yB = tap(b, size, wbi, l);
      // The input enters A in; A's echo feeds B, and B's feeds A back.
      in[wi] = static_cast<float>((xL + xR) * 0.5);
      back[wi] = static_cast<float>(yB * g);
      b[wbi] = static_cast<float>(yA * g);
      wi = wi + 1 >= sizeA ? 0 : wi + 1;
      wbi = wbi + 1 >= size ? 0 : wbi + 1;

      left[offset + i] = static_cast<float>(xL * dry + (yA * pingL + yB * pongL) * wet);
      right[offset + i] = static_cast<float>(xR * dry + (yA * pingR + yB * pongR) * wet);
    }

    w = wi;
    wb = wbi;
    grain = ph;
    reverseIn = rIn;
    reverseBack = rBack;
    len = step > -SLEW && step < SLEW ? target : l;
    pan[0] = static_cast<float>(pingL);
    pan[1] = static_cast<float>(pingR);
    pan[2] = static_cast<float>(pongL);
    pan[3] = static_cast<float>(pongR);
  }

 private:
  /** The most a line's length may move per sample: half — a swoop, not a click. */
  static constexpr double SLEW = 0.5;
  /** Below this a backwards reading's share is silent, and it is not read. */
  static constexpr double REVERSE_FLOOR = 1e-6;
  static constexpr double PI = 3.14159265358979323846;

  double sampleRate = 48000;
  std::vector<float> lineIn;
  std::vector<float> lineBack;
  std::vector<float> lineB;
  int w = 0;
  int wb = 0;
  /** The backwards grains' phase, 0..len samples. */
  double grain = 0;
  /** How much of each A line is read backwards now (0..1) and where it glides to. */
  double reverseIn = 0;
  double reverseBack = 0;
  double reverseInTarget = 0;
  double reverseBackTarget = 0;
  double len = 1;
  double target = 1;
  double gain = 0;
  bool fresh = true;

  /** The pan gains now and their targets: ping L/R, pong L/R. */
  float pan[4] = {};
  float panTarget[4] = {};
  double panCoef = 0;

  double lastTime = -1;
  int lastSync = -1;
  double lastTempo = -1;
  double lastFeedback = -1;
  double lastCenter = std::numeric_limits<double>::quiet_NaN();
  double lastWidth = std::numeric_limits<double>::quiet_NaN();
  int lastSide = -1;

  /** The line `len` samples behind the write index `w`, linearly interpolated. */
  static double tap(const float* line, int length, int w, double len) noexcept {
    double pos = w - len;
    if (pos < 0) pos += length;
    const int i0 = static_cast<int>(pos);
    const double frac = pos - i0;
    const int i1 = i0 + 1 >= length ? 0 : i0 + 1;
    return line[i0] + (static_cast<double>(line[i1]) - line[i0]) * frac;
  }

  /**
   * A line read backwards: two grains at phases `p1` and `p2` (half a period
   * apart), each `2·p + 1` samples behind the write index, so as its phase
   * runs 0..len it plays the len samples before it began back to front. `win`
   * is sin²(π·p1/len), the first grain's window; the second's is 1 − win.
   */
  static double reverseTap(const float* line, int length, int w, double p1, double p2, double win) noexcept {
    return tap(line, length, w, 2 * p1 + 1) * win + tap(line, length, w, 2 * p2 + 1) * (1 - win);
  }
};

}  // namespace dsp
