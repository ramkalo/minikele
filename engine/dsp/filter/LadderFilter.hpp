/**
 * The colorful filter: a 4-pole ladder lowpass with three resonance spikes and a saturation drive.
 *
 * Cutoff    — 20 Hz..20 kHz: where the main spike stands. The ladder is 12 dB down there with no resonance.
 * Resonance — 0..1: the ladder's feedback, which pushes the bass down as it lifts the cutoff (−14 dB at full), and the
 *             height of all three spikes: at the cutoff, an octave below and two octaves below, each lower one shorter.
 * Drive     — 0..1: the drive into two saturations, one inside the ladder's loop and one after the spikes. The level is
 *             made up (ladderDriveMakeup), so Drive changes the character, not the loudness.
 * Level     — the output gain, 0..1.
 *
 * Signal path, at twice the sample rate (util/Halfband.hpp): tanh(drive · (x − k · y)) / drive → four one-pole lowpasses
 * (y) → three resonators → tanh(drive · …) / drive → makeup. The loop has no delay in it: y is solved for as if the
 * ladder were linear, so the cutoff and the spikes stand where they should for a quiet signal (ladderMath.hpp), and the
 * saturation bounds the loop for a loud one at any setting.
 *
 * setParams() is block-rate; process() glides every coefficient to the new setting across the block, so sweeps don't
 * zipper.
 */
#pragma once

#include <cmath>

#include "../util/Halfband.hpp"
#include "../util/math.hpp"
#include "MorphFilter.hpp"
#include "ladderMath.hpp"

namespace dsp {

class LadderFilter {
 public:
  void prepare(double sampleRate) {
    rate = 2 * sampleRate;
    level.prepare(sampleRate);
    reset();
  }

  /** Silence it; the next block jumps straight to the setting. */
  void reset() noexcept {
    for (double& z : pole) z = 0;
    for (int i = 0; i < SPIKES; i++) ic1[i] = ic2[i] = 0;
    up.reset();
    down.reset();
    level.reset(levelTarget);
    fresh = true;
  }

  /** cutoff in Hz, resonance 0..1, drive 0..1, level 0..1. Block-rate. */
  void setParams(double cutoffHz, double resonance, double drive, double level = 1) noexcept {
    cutoff = clamp(cutoffHz, CUTOFF_MIN_HZ, CUTOFF_MAX_HZ);
    this->resonance = clamp(resonance, 0, 1);
    this->drive = clamp(drive, 0, 1);
    levelTarget = clamp(level, 0, 1);
  }

  /** Filters n samples of `buf` from `offset`, in place. */
  void process(float* buf, int offset, int n) DSP_NONBLOCKING {
    if (fresh) jump();
    else glide(n);
    for (int i = 0; i < n; i++) buf[offset + i] = static_cast<float>(tick(buf[offset + i]) * level.step(levelTarget));
    flushDenormals();
  }

  /** Jump straight to the setting, with no glide. */
  void jump() noexcept {
    fresh = false;
    compute(now);
    step = Coefficients{};
    level.reset(levelTarget);
  }

  /** One sample through the filter at the current coefficients (no level). */
  double tick(double x) noexcept {
    now.add(step);
    double a, b;
    up.tick(band, x, a, b);
    const double ya = run(a);
    const double yb = run(b);
    return down.tick(band, ya, yb);
  }

 private:
  /** Below this, filter state is inaudible and is flushed to zero. */
  static constexpr double DENORMAL = 1e-25;
  static constexpr int TAPS = 47;

  /** What glides across a block. */
  struct Coefficients {
    double g = 0;        // each pole's gain, G = t / (1 + t)
    double k = 0;        // the ladder's feedback
    double drive = 0;
    double makeup = 0;
    double a1[SPIKES] = {};
    double a2[SPIKES] = {};
    double a3[SPIKES] = {};
    double gain[SPIKES] = {};  // each resonator's band, its own damping included

    void add(const Coefficients& d) noexcept {
      g += d.g; k += d.k; drive += d.drive; makeup += d.makeup;
      for (int i = 0; i < SPIKES; i++) { a1[i] += d.a1[i]; a2[i] += d.a2[i]; a3[i] += d.a3[i]; gain[i] += d.gain[i]; }
    }
    /** This one as the per-sample step from `from` to it over 1 / inv samples. */
    void stepFrom(const Coefficients& from, double inv) noexcept {
      g = (g - from.g) * inv; k = (k - from.k) * inv; drive = (drive - from.drive) * inv; makeup = (makeup - from.makeup) * inv;
      for (int i = 0; i < SPIKES; i++) {
        a1[i] = (a1[i] - from.a1[i]) * inv; a2[i] = (a2[i] - from.a2[i]) * inv;
        a3[i] = (a3[i] - from.a3[i]) * inv; gain[i] = (gain[i] - from.gain[i]) * inv;
      }
    }
  };

  double rate = 96000;
  double cutoff = 1000;
  double resonance = 0;
  double drive = 0;
  Smoother level;
  double levelTarget = 1;
  /** The first block after prepare() or reset() jumps to its setting instead of gliding. */
  bool fresh = true;

  Coefficients now;
  Coefficients step;
  double pole[4] = {};
  double ic1[SPIKES] = {};
  double ic2[SPIKES] = {};
  Halfband<TAPS> band;
  Up2<TAPS> up;
  Down2<TAPS> down;

  /** One sample at twice the rate. */
  double run(double x) noexcept {
    const double g = now.g, h = 1 - g, k = now.k, drive = now.drive;
    // What the four poles would put out with no input, then the loop solved for its output.
    const double held = h * (g * (g * (g * pole[0] + pole[1]) + pole[2]) + pole[3]);
    const double g4 = g * g * g * g;
    const double y = (g4 * x + held) / (1 + k * g4);
    double out = std::tanh(drive * (x - k * y)) / drive;
    for (double& z : pole) {
      const double v = (out - z) * g;
      out = v + z;
      z = out + v;
    }
    for (int i = 0; i < SPIKES; i++) {
      const double v3 = out - ic2[i];
      const double v1 = now.a1[i] * ic1[i] + now.a2[i] * v3;
      const double v2 = ic2[i] + now.a2[i] * ic1[i] + now.a3[i] * v3;
      ic1[i] = 2 * v1 - ic1[i];
      ic2[i] = 2 * v2 - ic2[i];
      out += now.gain[i] * v1;
    }
    return std::tanh(drive * out) / drive * now.makeup;
  }

  void glide(int n) noexcept {
    if (n <= 0) return;
    compute(step);
    step.stepFrom(now, 1.0 / n);
  }

  /** The setting's coefficients. */
  void compute(Coefficients& c) const noexcept {
    LadderState s;
    ladderInto(resonance, s);
    double fc = cutoff;
    if (fc > rate * 0.245) fc = rate * 0.245;
    const double t = std::tan(PI * fc / rate);
    c.g = t / (1 + t);
    c.k = s.k;
    c.drive = ladderDriveGain(drive);
    c.makeup = ladderDriveMakeup(c.drive);
    for (int i = 0; i < SPIKES; i++, fc *= 0.5) {
      const double w = std::tan(PI * fc / rate);
      const double d = 1 / (1 + w * (w + 1 / SPIKE_Q));
      c.a1[i] = d;
      c.a2[i] = w * d;
      c.a3[i] = w * w * d;
      c.gain[i] = s.spike[i] / SPIKE_Q;
    }
  }

  /** Zero out state that has decayed into denormal range: inaudible, but slow on some CPUs. Once per block. */
  void flushDenormals() noexcept {
    const auto flush = [](double& z) { if (z > -DENORMAL && z < DENORMAL) z = 0; };
    for (double& z : pole) flush(z);
    for (int i = 0; i < SPIKES; i++) { flush(ic1[i]); flush(ic2[i]); }
  }
};

}  // namespace dsp
