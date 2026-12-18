/**
 * osc.custom-wavetable as a uniform module (Module.hpp): plays 1..64 imported harmonic frames (lemnos-wavetable/1)
 * baked into Engine.hpp via setFrames(), with continuous Position morphing, unison, Phase in, and Hard Sync.
 */
#pragma once

#include "../osc/CustomWavetableOscillator.hpp"
#include "Module.hpp"
#include "UnisonCopies.hpp"

namespace dsp {
namespace adapter {

class OscCustomWavetable : public Wrapper<OscCustomWavetable, 7> {
 public:
  static constexpr const char* ID = "osc.custom-wavetable";
  enum Param : int { Position, Octave, Semitones, Cents, PitchOffset, Level, PhaseReset };
  static constexpr ParamInfo PARAMS[] = {
      {"position", 0.0}, {"octave", 0.0}, {"semitones", 0.0}, {"cents", 0.0},
      {"pitch", 0.0}, {"level", 1.0}, {"phaseReset", 2.0},
  };
  enum Port : int { Pitch, Phase, SyncIn, Out, SyncOut, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"pitch", Direction::In, Kind::Control, Rate::Block, 1},
      {"phase", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"sync-in", Direction::In, Kind::Control, Rate::Sample, 1},
      {"out", Direction::Out, Kind::Audio, Rate::Sample, 1},
      {"sync-out", Direction::Out, Kind::Control, Rate::Sample, 1},
  };

  /** Binds custom harmonic frames (count × 64 floats) before prepare(). Generated Engine.hpp calls this. */
  void setFrames(const float* data, int count) {
    for (CustomWavetableOscillator& osc : oscs) osc.setFrames(data, count);
  }

  void prepare(double sampleRate, int maxBlock) {
    for (CustomWavetableOscillator& osc : oscs) osc.prepare(sampleRate);
    unison.prepare(maxBlock);
    apply();
  }

  void reset() noexcept {
    if (takeDirty()) apply();
    for (int i = 0; i < UNISON_MAX; i++) {
      oscs[i].reset();
      oscs[i].setPhase(unison.startPhase(i));
    }
  }

  void setInput(int port, double value) noexcept {
    if (port != Pitch) return;
    pitchHz = value;
    for (int i = 0; i < UNISON_MAX; i++) oscs[i].setPitch(unison.pitch(i, pitchHz));
  }

  void noteOn(const Note& note) noexcept {
    for (int i = 0; i < UNISON_MAX; i++) oscs[i].noteOn(note.sounding, unison.startPhase(i));
  }

  void setUnison(int count, const double* cents, double gain) noexcept {
    unison.set(count, cents, gain);
    for (int i = 0; i < UNISON_MAX; i++) oscs[i].setPitch(unison.pitch(i, pitchHz));
  }

  void ahead(const Io& io, int offset, int n) DSP_NONBLOCKING {
    float* out = io.channel(SyncOut, 0);
    if (!out) return;
    if (takeDirty()) apply();
    oscs[0].predictSync(out, offset, n, io.channel(SyncIn, 0));
  }

  void process(const Io& io, int offset, int n) DSP_NONBLOCKING {
    float* out = io.channel(Out, 0);
    if (!out) return;
    if (takeDirty()) apply();
    const float* pm = io.channel(Phase, 0);
    const float* sync = io.channel(SyncIn, 0);
    unison.play(out, offset, n, [this, pm, sync, offset](int i, float* buffer, int at, int count) {
      oscs[i].process(buffer, at, count, pm ? pm + offset - at : nullptr, sync ? sync + offset - at : nullptr);
    });
  }

 private:
  void apply() noexcept {
    for (CustomWavetableOscillator& osc : oscs)
      osc.setParams(values[Position], values[Octave], values[Semitones], values[Cents],
                    values[PitchOffset], values[Level], values[PhaseReset]);
  }

  CustomWavetableOscillator oscs[UNISON_MAX];
  UnisonCopies unison;
  double pitchHz = 440.0;
};

}  // namespace adapter
}  // namespace dsp
