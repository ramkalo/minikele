/** fx.soft-saturator as a uniform module (Module.hpp): mono in and out, processed in place with Mix. */
#pragma once

#include "../fx/Saturator.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class FxSoftSaturator : public Wrapper<FxSoftSaturator, 2> {
 public:
  static constexpr const char* ID = "fx.soft-saturator";
  enum Param : int { Drive, Mix };
  static constexpr ParamInfo PARAMS[] = {{"drive", 0.3}, {"mix", 0.25}};
  enum Port : int { AudioIn, AudioOut, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"audio-in", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"audio-out", Direction::Out, Kind::Audio, Rate::Sample, 1},
  };

  void prepare(double sampleRate, int /*maxBlock*/) {
    fx.prepare(sampleRate);
    apply();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
    fx.reset();
  }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    float* buf = io.channel(AudioOut, 0);
    if (!buf) return;
    if (takeDirty()) apply();
    copyIn(io.channel(AudioIn, 0), buf, offset, n);
    fx.process(buf, offset, n, values[Mix]);
  }

 private:
  void apply() noexcept { fx.setParams(values[Drive]); }

  Saturator fx;
};

}  // namespace adapter
}  // namespace dsp
