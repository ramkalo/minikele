/**
 * filter.morph as a uniform module (Module.hpp): two filters of which one plays (Model), stereo in and out, one setting
 * for both sides. Clean is the morphing filter (MorphFilter), Colorful the ladder with three spikes (LadderFilter).
 *
 * Each side has its own filters. A mono source reaches the input with its R normalled to its L: the same buffer on
 * both sides. Then one side runs and its output is copied to the right, so a mono-fed filter costs one filter.
 *
 * Only the model in use runs. Switching starts the other from rest and cross-fades to it over FADE_MS, both running.
 */
#pragma once

#include <algorithm>

#include "../filter/LadderFilter.hpp"
#include "../filter/MorphFilter.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class FilterMorph : public Wrapper<FilterMorph, 6> {
 public:
  static constexpr const char* ID = "filter.morph";
  enum Param : int { Shape, Cutoff, Resonance, Level, Model, Drive };
  static constexpr ParamInfo PARAMS[] = {{"shape", 2}, {"cutoff", 20000}, {"resonance", 0.1}, {"level", 1}, {"model", 0}, {"drive", 0}};
  enum Port : int { In, Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"in", Direction::In, Kind::Audio, Rate::Sample, 2},
      {"out", Direction::Out, Kind::Audio, Rate::Sample, 2},
  };

  /** How long a switch of Model cross-fades. */
  static constexpr double FADE_MS = 20;

  void prepare(double sampleRate, int /*maxBlock*/) {
    fadeStep = 1000 / (FADE_MS * sampleRate);
    left.prepare(sampleRate);
    right.prepare(sampleRate);
    reset();
  }

  void reset() noexcept {
    takeDirty();
    apply();
    colorful = values[Model] >= 0.5;
    fade = colorful ? 1 : 0;
    left.reset();
    right.reset();
  }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    float* outL = io.channel(Out, 0);
    float* outR = io.channel(Out, 1);
    if (!outL || !outR) return;
    if (takeDirty()) apply();
    const float* inL = io.channel(In, 0);
    const float* inR = io.channel(In, 1);
    const bool mono = inR == inL;
    const double from = fade;
    copyIn(inL, outL, offset, n);
    run(left, outL, offset, n);
    if (mono) {
      // One source on both sides (or none): the right is the left.
      std::copy(outL + offset, outL + offset + n, outR + offset);
      return;
    }
    // Both sides fade over the same samples.
    fade = from;
    copyIn(inR, outR, offset, n);
    run(right, outR, offset, n);
  }

 private:
  /** One side's two filters. */
  struct Side {
    MorphFilter clean;
    LadderFilter ladder;

    void prepare(double sampleRate) {
      clean.prepare(sampleRate);
      ladder.prepare(sampleRate);
    }
    void reset() noexcept {
      clean.reset();
      ladder.reset();
    }
  };

  void apply() noexcept {
    for (Side* side : {&left, &right}) {
      side->clean.setParams(values[Shape], values[Cutoff], values[Resonance], values[Level]);
      side->ladder.setParams(values[Cutoff], values[Resonance], values[Drive], values[Level]);
    }
    const bool next = values[Model] >= 0.5;
    if (next == colorful) return;
    colorful = next;
    // The filter coming in starts from rest, unless it is still fading out.
    for (Side* side : {&left, &right}) {
      if (colorful && fade <= 0) side->ladder.reset();
      else if (!colorful && fade >= 1) side->clean.reset();
    }
  }

  /** One side's n samples in place: the model in use, or while it is switching both, cross-faded. */
  void run(Side& side, float* buf, int offset, int n) noexcept {
    const double target = colorful ? 1 : 0;
    while (n > 0 && fade != target) {
      const int count = std::min(n, FADE_CHUNK);
      std::copy(buf + offset, buf + offset + count, other);
      side.clean.process(buf, offset, count);
      side.ladder.process(other, 0, count);
      for (int i = 0; i < count; i++) {
        fade = clamp(fade + (colorful ? fadeStep : -fadeStep), 0, 1);
        buf[offset + i] = static_cast<float>(buf[offset + i] + (other[i] - buf[offset + i]) * fade);
      }
      offset += count;
      n -= count;
    }
    if (n <= 0) return;
    if (colorful) side.ladder.process(buf, offset, n);
    else side.clean.process(buf, offset, n);
  }

  static constexpr int FADE_CHUNK = 64;

  Side left;
  Side right;
  float other[FADE_CHUNK] = {};
  bool colorful = false;
  /** How much of Colorful is heard: 0 Clean, 1 Colorful, between them while switching. */
  double fade = 0;
  double fadeStep = 1;
};

}  // namespace adapter
}  // namespace dsp
