/**
 * mod.keytrack as a uniform module (Module.hpp): the key a note was played on, across the whole keyboard through the curve, the direction and
 * the Polarity Window, times Intensity, −1..1, a Mod mode source. It takes the key at each note-on and holds it for the note.
 */
#pragma once

#include <algorithm>

#include "../mod/Keytrack.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class ModKeytrack : public Wrapper<ModKeytrack, 5> {
 public:
  static constexpr const char* ID = "mod.keytrack";
  enum Param : int { DirectionChoice, Curve, Low, High, Intensity };
  static constexpr ParamInfo PARAMS[] = {{"direction", KEYTRACK_DIRECTION_DEFAULT}, {"curve", KEYTRACK_CURVE_DEFAULT},
                                         {"low", KEYTRACK_LOW_DEFAULT},             {"high", KEYTRACK_HIGH_DEFAULT},
                                         {"intensity", KEYTRACK_INTENSITY_DEFAULT}};
  enum Port : int { Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {{"out", Direction::Out, Kind::Control, Rate::Sample, 1}};

  void prepare(double /*sampleRate*/, int /*maxBlock*/) { apply(); }

  void reset() noexcept {
    if (takeDirty()) apply();
  }

  void noteOn(const Note& note) noexcept { keytrack.noteOn(note.note); }

  /** The value this voice holds now, −1..1. */
  double current() const noexcept { return keytrack.value(); }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    if (takeDirty()) apply();
    if (float* out = io.channel(Out, 0)) std::fill(out + offset, out + offset + n, static_cast<float>(current()));
  }

 private:
  void apply() noexcept { keytrack.setParams(values[DirectionChoice], values[Curve], values[Low], values[High], values[Intensity]); }

  Keytrack keytrack;
};

}  // namespace adapter
}  // namespace dsp
