/**
 * osc.hax as a uniform module (Module.hpp): the HAX harmonic oscillator, played at its Pitch input, as up to
 * UNISON_MAX detuned copies summed into its output (setUnison, UnisonCopies.hpp). Supports Phase in, Sync in, and
 * Sync out identically to osc.wavetable.
 */
#pragma once

#include "../osc/HaxOscillator.hpp"
#include "Module.hpp"
#include "UnisonCopies.hpp"

namespace dsp {
namespace adapter {

class OscHax : public Wrapper<OscHax, 23> {
 public:
  static constexpr const char* ID = "osc.hax";
  enum Param : int {
    Fundamental,
    Mix1, Harmonic1, DropOff1, Start1,
    Mix2, Harmonic2, DropOff2, Start2,
    Mix3, Harmonic3, DropOff3, Start3,
    Mix4, Harmonic4, DropOff4, Start4,
    Octave, Semitones, Cents, PitchOffset, Level, PhaseReset
  };
  static constexpr ParamInfo PARAMS[] = {
      {"fundamental", 1.0},
      {"mix1", 0.5}, {"harmonic1", 0.0}, {"dropOff1", 2.0}, {"start1", 1.0},
      {"mix2", 0.0}, {"harmonic2", 1.0}, {"dropOff2", 2.0}, {"start2", 1.0},
      {"mix3", 0.0}, {"harmonic3", 2.0}, {"dropOff3", 2.0}, {"start3", 1.0},
      {"mix4", 0.0}, {"harmonic4", 4.0}, {"dropOff4", 2.0}, {"start4", 1.0},
      {"octave", 0.0}, {"semitones", 0.0}, {"cents", 0.0}, {"pitch", 0.0}, {"level", 1.0}, {"phaseReset", 2.0},
  };
  enum Port : int { Pitch, Phase, SyncIn, Out, SyncOut, PORT_COUNT };
  static constexpr PortInfo PORTS[] = {
      {"pitch", Direction::In, Kind::Control, Rate::Block, 1},
      {"phase", Direction::In, Kind::Audio, Rate::Sample, 1},
      {"sync-in", Direction::In, Kind::Control, Rate::Sample, 1},
      {"out", Direction::Out, Kind::Audio, Rate::Sample, 1},
      {"sync-out", Direction::Out, Kind::Control, Rate::Sample, 1},
  };

  void prepare(double sampleRate, int maxBlock) {
    for (HaxOscillator& osc : oscs) osc.prepare(sampleRate);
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

  /** Current post-modulation harmonic parameter (indices 0..16 = fundamental, mix1..start4) for editor capture. */
  double watched(int index) const noexcept { return index >= 0 && index < 17 ? values[index] : 0.0; }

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
    const HaxSlot slots[HAX_SLOTS] = {
        {values[Mix1], values[Harmonic1], values[DropOff1], values[Start1]},
        {values[Mix2], values[Harmonic2], values[DropOff2], values[Start2]},
        {values[Mix3], values[Harmonic3], values[DropOff3], values[Start3]},
        {values[Mix4], values[Harmonic4], values[DropOff4], values[Start4]},
    };
    for (HaxOscillator& osc : oscs)
      osc.setParams(values[Fundamental], slots, values[Octave], values[Semitones], values[Cents],
                    values[PitchOffset], values[Level], values[PhaseReset]);
  }

  HaxOscillator oscs[UNISON_MAX];
  UnisonCopies unison;
  double pitchHz = 440.0;
};

}  // namespace adapter
}  // namespace dsp
