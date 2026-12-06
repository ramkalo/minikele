/** mod.vibrato as a uniform module (Module.hpp): one sine on two outputs, each −1..1 at its own intensity, which keeps time even with both unwired. */
#pragma once

#include "../mod/Vibrato.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class ModVibrato : public Wrapper<ModVibrato, 3> {
 public:
  static constexpr const char* ID = "mod.vibrato";
  enum Param : int { RateHz, Intensity1, Intensity2 };
  static constexpr ParamInfo PARAMS[] = {{"rate", 5}, {"intensity1", 0}, {"intensity2", 0}};
  enum Port : int { Out1, Out2, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"out1", Direction::Out, Kind::Control, Rate::Sample, 1},
      {"out2", Direction::Out, Kind::Control, Rate::Sample, 1},
  };

  void prepare(double sampleRate, int /*maxBlock*/) {
    vibrato.prepare(sampleRate);
    apply();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
    vibrato.reset();
  }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    if (takeDirty()) apply();
    float* out1 = io.channel(Out1, 0);
    float* out2 = io.channel(Out2, 0);
    if (out1 || out2) vibrato.process(out1, out2, offset, n);
    else vibrato.advance(n);
  }

 private:
  void apply() noexcept { vibrato.setParams(values[RateHz], values[Intensity1], values[Intensity2]); }

  Vibrato vibrato;
};

}  // namespace adapter
}  // namespace dsp
