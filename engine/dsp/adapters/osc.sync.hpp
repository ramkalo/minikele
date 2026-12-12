/**
 * osc.sync as a uniform module (Module.hpp): a master oscillator's sync signal in, the same out while Sync is on. All of
 * it is its ahead step, before the oscillators it syncs render; process() has nothing left to do.
 */
#pragma once

#include "../osc/HardSync.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class OscSync : public Wrapper<OscSync, 1> {
 public:
  static constexpr const char* ID = "osc.sync";
  enum Param : int { Sync };
  static constexpr ParamInfo PARAMS[] = {{"sync", 0}};
  enum Port : int { SyncIn, SyncOut, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"sync-in", Direction::In, Kind::Control, Rate::Sample, 1},
      {"sync-out", Direction::Out, Kind::Control, Rate::Sample, 1},
  };

  void prepare(double /*sampleRate*/, int /*maxBlock*/) { apply(); }

  void reset() noexcept {
    if (takeDirty()) apply();
  }

  void ahead(const Io& io, int offset, int n) DSP_NONBLOCKING {
    float* out = io.channel(SyncOut, 0);
    if (!out) return;
    if (takeDirty()) apply();
    sync.process(io.channel(SyncIn, 0), out, offset, n);
  }

  void process(const Io& /*io*/, int /*offset*/, int /*n*/) DSP_NONBLOCKING {}

 private:
  void apply() noexcept { sync.setParams(values[Sync]); }

  HardSync sync;
};

}  // namespace adapter
}  // namespace dsp
