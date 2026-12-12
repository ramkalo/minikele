/**
 * Four-stage envelope: Attack, Decay, Sustain, Release.
 *
 * Attack, Decay, Release — stage times in seconds, STAGE_MIN..STAGE_MAX.
 * Sustain     — the plateau's level, 0..1. A change while a note sounds glides there over SUSTAIN_SMOOTH_MS, so a
 *               moved sustain never steps the level it shapes.
 * Attack and Release curves — 0 (linear) to 1 (the most exponential); each stage bows below its straight line: the
 *               attack rises slowly, then steeply; the release falls fast, then tails off. Each is baked into its own
 *               small table when it moves (envelopeCurves.hpp). The decay is always a straight line.
 * Intensity   — scales the whole output, 0..1. A change while a note sounds glides there over INTENSITY_SMOOTH_MS, so a
 *               moved intensity never zippers the level it shapes.
 *
 * No allocation after construction; setParams() is block-rate and rebakes a curve table only when that curve changed.
 */
#pragma once

#include <cmath>

#include "../util/math.hpp"
#include "envelopeCurves.hpp"

namespace dsp {

/** The shortest and longest stage, in seconds. */
constexpr double STAGE_MIN = 0.001;
constexpr double STAGE_MAX = 20;

/** The glide of the plateau to a moved Sustain, in ms (a one-pole time constant). */
constexpr double SUSTAIN_SMOOTH_MS = 20;

/** The glide to a moved Intensity, in ms (a one-pole time constant): the VCA Gain's (GAIN_SMOOTH_MS). */
constexpr double INTENSITY_SMOOTH_MS = 5;

/** How long a note that resets a sounding envelope takes to bring it down to 0 before its Attack, in ms. */
constexpr double RESET_MS = 2;

namespace EgStage {
enum : int {
  Idle = 0,
  Attack = 1,
  Decay = 2,
  Sustain = 3,
  Release = 4,
};
}

class Envelope {
 public:
  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    reset();
  }

  void reset() noexcept {
    stage = EgStage::Idle;
    pos = 0;
    len = 1;
    releaseFrom = 0;
    attackFrom = 0;
    resetLeft = 0;
    plateau = sustain;
    intensityNow = intensity;
  }

  /**
   * Stage times in seconds, sustain 0..1, the attack and release curves 0..1 and intensity 0..1.
   * Block-rate. A stage's new time applies from its next start.
   */
  void setParams(double attack, double decay, double sustain, double release, double attackCurve = 0,
                 double releaseCurve = 0, double intensity = 1) noexcept {
    const double sr = sampleRate;
    lenAttack = toSamples(clamp(attack, STAGE_MIN, STAGE_MAX), sr);
    lenDecay = toSamples(clamp(decay, STAGE_MIN, STAGE_MAX), sr);
    lenRelease = toSamples(clamp(release, STAGE_MIN, STAGE_MAX), sr);
    this->sustain = clamp(sustain, 0, 1);
    plateauKeep = std::exp(-1 / (sr * SUSTAIN_SMOOTH_MS * 0.001));
    this->intensity = clamp(intensity, 0, 1);
    intensityKeep = std::exp(-1 / (sr * INTENSITY_SMOOTH_MS * 0.001));
    // Exponential only: the attack's table bends to a slow start (positive), the release's to a fast start
    // (negative), so it falls fast and tails off.
    curveTables.update(CURVE_ATTACK, clamp(attackCurve, 0, 1));
    curveTables.update(CURVE_RELEASE, -clamp(releaseCurve, 0, 1));
  }

  /**
   * Starts the Attack. A retrigger while it still sounds attacks from the current level, so it never steps; with
   * `fromZero` it first falls to 0 in a straight line over RESET_MS, the Attack waiting at its start, then attacks from 0.
   */
  void noteOn(bool fromZero = false) noexcept {
    // A silent envelope starts on the Sustain set now; one still sounding keeps gliding to it.
    if (stage == EgStage::Idle) {
      plateau = sustain;
      intensityNow = intensity;
    }
    attackFrom = stage == EgStage::Idle ? 0 : level();
    resetLeft = fromZero && attackFrom > 0 ? resetSamples() : 0;
    stage = EgStage::Attack;
    pos = 0;
    len = lenAttack;
  }

  void noteOff() noexcept {
    if (stage == EgStage::Idle || stage == EgStage::Release) return;
    // Release from where the plateau actually is, so it never steps.
    releaseFrom = level();
    resetLeft = 0;
    stage = EgStage::Release;
    pos = 0;
    len = lenRelease;
  }

  bool isActive() const noexcept { return stage != EgStage::Idle; }

  /** True once the envelope has finished releasing and output is silent. */
  bool isFinished() const noexcept { return stage == EgStage::Idle; }

  int currentStage() const noexcept { return stage; }

  /** How far through the current stage, 0..1: 0 while idle or sustaining (they have no length). */
  double stageProgress() const noexcept {
    if (stage == EgStage::Idle || stage == EgStage::Sustain) return 0;
    const double p = len > 0 ? pos / len : 0;
    return p < 0 ? 0 : p > 1 ? 1 : p;
  }

  /** Current output, including intensity. */
  double value() const noexcept { return shaped(); }

  /**
   * Per-sample output, n samples from offset (overwriting). Used where the envelope shapes a signal sample by sample,
   * an amp envelope; a modulation source can call advance() instead.
   */
  void process(float* out, int offset, int n) DSP_NONBLOCKING {
    for (int i = 0; i < n; i++) {
      out[offset + i] = static_cast<float>(shaped());
      step();
    }
  }

  /**
   * Advance without evaluating every sample, and return the value landed on.
   *
   * Modulation targets receive a start/end pair per block and interpolate between
   * them, so the curve only needs evaluating at the block edges. The state machine
   * still advances sample-accurately — it is only counters.
   */
  double advance(int n) DSP_NONBLOCKING {
    double left = n;
    while (left > 0 && stage != EgStage::Idle) {
      if (resetLeft > 0) {
        const double take = left < resetLeft ? left : resetLeft;
        fall(take);
        left -= take;
        continue;
      }
      if (stage == EgStage::Sustain) {
        pos += left;
        left = 0;
        break;
      }
      const double remain = len - pos;
      const double take = left < remain ? left : remain;
      pos += take;
      left -= take;
      if (pos >= len) nextStage();
    }
    if (plateau != sustain && n > 0) plateau += (sustain - plateau) * (1 - std::pow(plateauKeep, n));
    if (stage != EgStage::Idle && intensityNow != intensity && n > 0) intensityNow += (intensity - intensityNow) * (1 - std::pow(intensityKeep, n));
    return shaped();
  }

 private:
  static constexpr double MIN_STAGE_SAMPLES = 1;

  double sampleRate = 48000;

  int stage = EgStage::Idle;
  double pos = 0;
  double len = 1;

  double lenAttack = 1;
  double lenDecay = 1;
  double lenRelease = 1;

  double sustain = 0.7;
  double plateau = 0.7;      // where the plateau is now: glides to sustain
  double plateauKeep = 0;    // how much of the gap to sustain one sample keeps
  double intensity = 1;      // the Intensity set
  double intensityNow = 1;   // where it is now: glides to intensity
  double intensityKeep = 0;  // how much of the gap to intensity one sample keeps
  double releaseFrom = 0;
  double attackFrom = 0;
  double resetLeft = 0;      // samples left of a reset's fall to 0; the Attack waits for it

  CurveTables curveTables;
  const float* curves = curveTables.tables;
  static constexpr int curveBase = 0;

  static double toSamples(double seconds, double sampleRate) noexcept {
    const double n = roundHalfUp(seconds * sampleRate);
    return n < MIN_STAGE_SAMPLES ? MIN_STAGE_SAMPLES : n;
  }

  double resetSamples() const noexcept { return toSamples(RESET_MS * 0.001, sampleRate); }

  /** `n` samples of a reset's fall; once it lands, the Attack runs from 0. */
  void fall(double n) noexcept {
    resetLeft -= n;
    if (resetLeft <= 0) {
      resetLeft = 0;
      attackFrom = 0;
    }
  }

  void step() noexcept {
    if (stage == EgStage::Idle) return;
    plateau += (sustain - plateau) * (1 - plateauKeep);
    intensityNow += (intensity - intensityNow) * (1 - intensityKeep);
    if (resetLeft > 0) return fall(1);
    if (stage == EgStage::Sustain) {
      pos++;
      return;
    }
    pos++;
    if (pos >= len) nextStage();
  }

  void nextStage() noexcept {
    pos = 0;
    switch (stage) {
      case EgStage::Attack:
        stage = EgStage::Decay;
        len = lenDecay;
        break;
      case EgStage::Decay:
        stage = EgStage::Sustain;
        len = MIN_STAGE_SAMPLES;
        break;
      case EgStage::Release:
        stage = EgStage::Idle;
        len = MIN_STAGE_SAMPLES;
        break;
      default:
        stage = EgStage::Idle;
        len = MIN_STAGE_SAMPLES;
        break;
    }
  }

  /** Envelope level 0..1, before intensity. */
  double level() const noexcept {
    const double p = len > 0 ? pos / len : 0;
    switch (stage) {
      case EgStage::Idle:
        return 0;
      case EgStage::Attack:
        if (resetLeft > 0) return attackFrom * resetLeft / resetSamples();
        return attackFrom + (1 - attackFrom) * curveAt(curves, curveBase + CURVE_ATTACK * CURVE_RES, p);
      case EgStage::Decay:
        return 1 + (plateau - 1) * p;
      case EgStage::Sustain:
        return plateau;
      case EgStage::Release:
        return releaseFrom * (1 - curveAt(curves, curveBase + CURVE_RELEASE * CURVE_RES, p));
      default:
        return 0;
    }
  }

  /** Output: level scaled by the gliding intensity. */
  double shaped() const noexcept { return level() * intensityNow; }
};

}  // namespace dsp
