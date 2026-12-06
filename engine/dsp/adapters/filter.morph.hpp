/**
 * filter.morph as a uniform module (Module.hpp): the morphing filter, stereo in and out, one setting for both sides.
 *
 * Each side has its own MorphFilter. A mono source reaches the input with its R normalled to its L: the same buffer on
 * both sides. Then one filter runs and its output is copied to the right, so a mono-fed filter costs one filter.
 */
#pragma once

#include <algorithm>

#include "../filter/MorphFilter.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class FilterMorph : public Wrapper<FilterMorph, 4> {
 public:
  static constexpr const char* ID = "filter.morph";
  enum Param : int { Shape, Cutoff, Resonance, Level };
  static constexpr ParamInfo PARAMS[] = {{"shape", 2}, {"cutoff", 20000}, {"resonance", 0.1}, {"level", 1}};
  enum Port : int { In, Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"in", Direction::In, Kind::Audio, Rate::Sample, 2},
      {"out", Direction::Out, Kind::Audio, Rate::Sample, 2},
  };

  void prepare(double sampleRate, int /*maxBlock*/) {
    left.prepare(sampleRate);
    right.prepare(sampleRate);
    apply();
    left.reset();
    right.reset();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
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
    copyIn(inL, outL, offset, n);
    left.process(outL, offset, n);
    if (inR == inL) {
      // One source on both sides (or none): the right is the left.
      std::copy(outL + offset, outL + offset + n, outR + offset);
      return;
    }
    copyIn(inR, outR, offset, n);
    right.process(outR, offset, n);
  }

 private:
  void apply() noexcept {
    left.setParams(values[Shape], values[Cutoff], values[Resonance], values[Level]);
    right.setParams(values[Shape], values[Cutoff], values[Resonance], values[Level]);
  }

  MorphFilter left;
  MorphFilter right;
};

}  // namespace adapter
}  // namespace dsp
