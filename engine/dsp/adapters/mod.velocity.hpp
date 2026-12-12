/**
 * mod.velocity as a uniform module (Module.hpp): the velocity a note was played at through its curve (Low at the softest
 * note, High at the hardest, bowed by Bend), 0..1, a Mod mode source (mod/Velocity.hpp). It takes the velocity at each
 * note-on and holds it for the note.
 */
#pragma once

#include <algorithm>

#include "../mod/Velocity.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class ModVelocity : public Wrapper<ModVelocity, 3> {
 public:
  static constexpr const char* ID = "mod.velocity";
  enum Param : int { Low, High, Bend };
  static constexpr ParamInfo PARAMS[] = {{"low", VELOCITY_LOW_DEFAULT}, {"high", VELOCITY_HIGH_DEFAULT}, {"bend", VELOCITY_BEND_DEFAULT}};
  enum Port : int { Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {{"out", Direction::Out, Kind::Control, Rate::Sample, 1}};

  void prepare(double /*sampleRate*/, int /*maxBlock*/) { apply(); }

  void reset() noexcept {
    if (takeDirty()) apply();
  }

  void noteOn(const Note& note) noexcept { source.noteOn(note.velocity); }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    if (takeDirty()) apply();
    if (float* out = io.channel(Out, 0)) std::fill(out + offset, out + offset + n, static_cast<float>(source.value()));
  }

 private:
  void apply() noexcept { source.setParams(values[Low], values[High], values[Bend]); }

  VelocitySource source;
};

}  // namespace adapter
}  // namespace dsp
