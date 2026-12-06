/** osc.cross-mod as a uniform module (Module.hpp): two mono modulators in, each at its own amount, one phase signal out. */
#pragma once

#include "../osc/CrossMod.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class OscCrossMod : public Wrapper<OscCrossMod, 2> {
 public:
  static constexpr const char* ID = "osc.cross-mod";
  enum Param : int { Amount1, Amount2 };
  static constexpr ParamInfo PARAMS[] = {{"amount1", 0}, {"amount2", 0}};
  enum Port : int { Mod1, Mod2, Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"mod-1", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"mod-2", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"out", Direction::Out, Kind::Audio, Rate::Sample, 1},
  };

  void prepare(double sampleRate, int /*maxBlock*/) {
    cross.prepare(sampleRate);
    apply();
    cross.reset();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
    cross.reset();
  }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    float* out = io.channel(Out, 0);
    if (!out) return;
    if (takeDirty()) apply();
    cross.process(io.channel(Mod1, 0), io.channel(Mod2, 0), out, offset, n);
  }

 private:
  void apply() noexcept { cross.setParams(values[Amount1], values[Amount2]); }

  CrossMod cross;
};

}  // namespace adapter
}  // namespace dsp
