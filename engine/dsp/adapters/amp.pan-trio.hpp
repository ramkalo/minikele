/**
 * amp.pan-trio as a uniform module (Module.hpp): three mono pathways in, each panned with constant power by its own pan
 * onto its own stereo output, and Mix out, the three panned pathways summed into one stereo output; an unwired pathway
 * output goes to scratch.
 */
#pragma once

#include <vector>

#include "../amp/PanTrio.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class AmpPanTrio : public Wrapper<AmpPanTrio, 3> {
 public:
  static constexpr const char* ID = "amp.pan-trio";
  enum Param : int { PanA1, PanP, PanA2 };
  static constexpr ParamInfo PARAMS[] = {{"panA1", -0.5}, {"panP", 0}, {"panA2", 0.5}};
  enum Port : int { A1In, PIn, A2In, A1Out, POut, A2Out, MixOut, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"a1-in", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"p-in", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"a2-in", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"a1-out", Direction::Out, Kind::Audio, Rate::Sample, 2},
      {"p-out", Direction::Out, Kind::Audio, Rate::Sample, 2},
      {"a2-out", Direction::Out, Kind::Audio, Rate::Sample, 2},
      {"mix-out", Direction::Out, Kind::Audio, Rate::Sample, 2},
  };

  void prepare(double sampleRate, int maxBlock) {
    block = maxBlock;
    // Two channels of scratch per output, so a pathway plays with the others' outputs unwired.
    scratch.assign(static_cast<std::size_t>(6 * maxBlock), 0.0f);
    trio.prepare(sampleRate);
    apply();
    trio.reset();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
    trio.reset();
  }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    if (!io.wired(A1Out) && !io.wired(POut) && !io.wired(A2Out) && !io.wired(MixOut)) return;
    if (takeDirty()) apply();
    float* a1Left = out(io, A1Out, 0);
    float* a1Right = out(io, A1Out, 1);
    float* pLeft = out(io, POut, 0);
    float* pRight = out(io, POut, 1);
    float* a2Left = out(io, A2Out, 0);
    float* a2Right = out(io, A2Out, 1);
    trio.process(io.channel(A1In, 0), io.channel(PIn, 0), io.channel(A2In, 0), a1Left, a1Right, pLeft, pRight, a2Left, a2Right, offset, n);
    // Mix out: the three panned pathways summed, side by side.
    float* mixLeft = io.channel(MixOut, 0);
    float* mixRight = io.channel(MixOut, 1);
    for (int s = 0; s < n; s++) {
      const int i = offset + s;
      if (mixLeft) mixLeft[i] = a1Left[i] + pLeft[i] + a2Left[i];
      if (mixRight) mixRight[i] = a1Right[i] + pRight[i] + a2Right[i];
    }
  }

 private:
  void apply() noexcept { trio.setParams(values[PanA1], values[PanP], values[PanA2]); }

  /** An output channel: the wired buffer, else this one's scratch. */
  float* out(const Io& io, int port, int ch) noexcept {
    float* wired = io.channel(port, ch);
    return wired ? wired : scratch.data() + (2 * (port - A1Out) + ch) * block;
  }

  PanTrio trio;
  std::vector<float> scratch;
  int block = 0;
};

}  // namespace adapter
}  // namespace dsp
