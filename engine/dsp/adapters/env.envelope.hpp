/** env.envelope as a uniform module (Module.hpp): the ADSR envelope, holding its voice until its release ends. */
#pragma once

#include "../env/Envelope.hpp"
#include "Module.hpp"

namespace dsp {
namespace adapter {

class EnvEnvelope : public Wrapper<EnvEnvelope, 7> {
 public:
  static constexpr const char* ID = "env.envelope";
  enum Param : int { Attack, Decay, Sustain, Release, AttackCurve, ReleaseCurve, Intensity };
  static constexpr ParamInfo PARAMS[] = {{"attack", 0.005},  {"decay", 0.25},     {"sustain", 0.7},  {"release", 0.3},
                                         {"attackCurve", 0}, {"releaseCurve", 0}, {"intensity", 1}};
  enum Port : int { Out, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {{"out", Direction::Out, Kind::Control, Rate::Sample, 1}};

  void prepare(double sampleRate, int /*maxBlock*/) {
    env.prepare(sampleRate);
    apply();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
    env.reset();
  }

  void noteOn(const Note& note) noexcept { env.noteOn(note.reset); }
  void noteOff() noexcept { env.noteOff(); }
  bool finished() const noexcept { return env.isFinished(); }

  /** The stage running (EgStage: 0 idle … 4 release) and how far through it, 0..1, for a pad that shows it. */
  int stage() const noexcept { return env.currentStage(); }
  double stageProgress() const noexcept { return env.stageProgress(); }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    if (takeDirty()) apply();
    if (float* out = io.channel(Out, 0)) env.process(out, offset, n);
    else env.advance(n);
  }

 private:
  void apply() noexcept {
    env.setParams(values[Attack], values[Decay], values[Sustain], values[Release], values[AttackCurve],
                  values[ReleaseCurve], values[Intensity]);
  }

  Envelope env;
};

}  // namespace adapter
}  // namespace dsp
