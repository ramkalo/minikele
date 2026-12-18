/**
 * util.tunnel as a uniform module (Module.hpp): the settings a tunnel display draws (library/ui/tunnel.js), with no
 * signals. The engine applies routes and sums to them as to any block's; the page reads them back, as they are after
 * modulation, through the watch list (`watched`, src/shared/pad-watch.js), with the tops of its Spawn setting and the
 * note-ons its voice was given (dsp::TunnelCounter). It changes no sound.
 *
 * The generator runs it after the voices are summed (Global) and, as its part says ("everyVoice": true), a copy in
 * every voice too: the Global copy is what the tunnel shows in Mono (a voice's source reaching it through the tap: the
 * newest sounding note's, held while none sounds), each voice's copy what its own shapes show in Poly.
 */
#pragma once

#include <array>

#include "../util/TunnelCounter.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class UtilTunnel : public Wrapper<UtilTunnel, 12> {
 public:
  static constexpr const char* ID = "util.tunnel";
  enum Param : int { Speed, StrokeWidth, Opacity, Color, RotationSpeed, Angle, OriginX, OriginY, Spawn, Shape, SpawnBy, Voices };
  static constexpr ParamInfo PARAMS[] = {
      {"speed", 2.0}, {"strokeWidth", 0.2}, {"opacity", 1.0}, {"color", 0.0}, {"rotationSpeed", 0.0}, {"angle", 0.0},
      {"originX", 0.0}, {"originY", 0.0}, {"spawn", 0.0}, {"shape", 1.0}, {"spawnBy", 0.0}, {"voices", 0.0},
  };
  enum Port : int { PORT_COUNT };
  static constexpr std::array<PortInfo, 0> PORTS = {};

  void prepare(double /*sampleRate*/, int /*maxBlock*/) { counter.reset(); }
  void reset() noexcept { counter.reset(); }

  void noteOn(const Note& /*note*/) noexcept { counter.note(); }

  /** One block: its Spawn setting as routing left it, for the tops. */
  void process(const Io& /*io*/, int /*offset*/, int /*n*/) DSP_NONBLOCKING { counter.spawn(values[Spawn]); }

  /** A setting as it is now, modulation applied (the page's watch values, in PARAMS order). */
  double watched(int index) const noexcept { return index >= 0 && index < PARAM_COUNT ? values[index] : 0.0; }
  double peaks() const noexcept { return counter.peaks(); }
  double notes() const noexcept { return counter.notes(); }

 private:
  TunnelCounter counter;
};

}  // namespace adapter
}  // namespace dsp
