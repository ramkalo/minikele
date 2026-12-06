/**
 * fx.eq-balance as a uniform module (Module.hpp): the tilt, stereo in and out, one setting for both sides.
 *
 * Each side has its own EqBalance. A mono source reaches the input with its R normalled to its L: the same buffer on
 * both sides. Then one runs and its output is copied to the right, so a mono-fed balance costs one.
 */
#pragma once

#include <algorithm>

#include "../fx/EqBalance.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class FxEqBalance : public Wrapper<FxEqBalance, 1> {
 public:
  static constexpr const char* ID = "fx.eq-balance";
  enum Param : int { Tilt };
  static constexpr ParamInfo PARAMS[] = {{"tilt", 0}};
  enum Port : int { In, Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"in", Direction::In, Kind::Audio, Rate::Sample, 2},
      {"out", Direction::Out, Kind::Audio, Rate::Sample, 2},
  };

  void prepare(double sampleRate, int /*maxBlock*/) {
    apply();
    left.prepare(sampleRate);
    right.prepare(sampleRate);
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
    left.setTilt(values[Tilt]);
    right.setTilt(values[Tilt]);
  }

  EqBalance left;
  EqBalance right;
};

}  // namespace adapter
}  // namespace dsp
