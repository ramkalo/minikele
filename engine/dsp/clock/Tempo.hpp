/**
 * The synth's tempo: the one BPM every tempo-synced block follows (a step sequencer's steps, a synced LFO's cycle, a
 * synced delay's time, an arpeggiator's division), and what it is set to follow.
 *
 * Tempo — beats per minute, TEMPO_MIN_BPM..TEMPO_MAX_BPM. A synth with no Tempo block runs at TEMPO_DEFAULT_BPM.
 * Clock source — what the tempo and the transport follow: Internal (the Tempo param), Host (the plugin host's
 *   transport) or MIDI (incoming MIDI clock, 24 per quarter note, with start, stop and continue).
 *
 * MidiClock follows incoming MIDI clock: each tick (0xF8) is timed in samples, and its tempo is the average of the last
 * MIDI_CLOCK_SPAN tick intervals. A Start (0xFA) begins the average again. It follows while ticks keep coming: one
 * MIDI_CLOCK_STALE_S after the last tick it no longer does. Stop and Continue change nothing here: the note sources do
 * not start or stop with them (not built).
 *
 * Pure arithmetic; nothing allocates.
 */
#pragma once

#include "../util/math.hpp"

namespace dsp {

constexpr double TEMPO_MIN_BPM = 30;
constexpr double TEMPO_MAX_BPM = 300;
constexpr double TEMPO_DEFAULT_BPM = 120;

constexpr int CLOCK_INTERNAL = 0;
constexpr int CLOCK_HOST = 1;
constexpr int CLOCK_MIDI = 2;
constexpr const char* CLOCK_SOURCE_LABELS[] = {"Internal", "Host", "MIDI"};

/** MIDI clock ticks per quarter note. */
constexpr int MIDI_CLOCK_PPQN = 24;
/** How many tick intervals the followed tempo averages: one beat's. */
constexpr int MIDI_CLOCK_SPAN = MIDI_CLOCK_PPQN;
/** Seconds after the last tick that MIDI clock is no longer followed (longer than a tick at TEMPO_MIN_BPM). */
constexpr double MIDI_CLOCK_STALE_S = 0.5;

class Tempo {
 public:
  /** Tempo in BPM (clamped to its range) and clock source 0..2 (rounded). */
  void setParams(double tempo, double clockSource) noexcept {
    beats = clamp(tempo, TEMPO_MIN_BPM, TEMPO_MAX_BPM);
    clock = static_cast<int>(clamp(roundHalfUp(clockSource), 0, 2));
  }

  /** The BPM every synced block follows. */
  double bpm() const noexcept { return beats; }

  int clockSource() const noexcept { return clock; }

 private:
  double beats = TEMPO_DEFAULT_BPM;
  int clock = CLOCK_INTERNAL;
};

class MidiClock {
 public:
  void prepare(double sampleRate) noexcept {
    rate = sampleRate > 0 ? sampleRate : 48000;
    restart();
  }

  /** A Start (0xFA): the average begins again from the next tick. */
  void restart() noexcept { count = 0; at = 0; }

  /** A tick (0xF8) at `sample`, counted from the engine's start. */
  void tick(double sample) noexcept {
    times[at] = sample;
    at = (at + 1) % RING;
    if (count < RING) count++;
  }

  /** Whether the clock is followed at `now`: two ticks at least, the last within MIDI_CLOCK_STALE_S. */
  bool following(double now) const noexcept { return count >= 2 && now - newest() <= MIDI_CLOCK_STALE_S * rate; }

  /** The followed tempo in BPM (clamped to the Tempo's range), or 0 before two ticks. */
  double bpm() const noexcept {
    if (count < 2) return 0;
    const double oldest = times[(at + RING - count) % RING], interval = (newest() - oldest) / (count - 1);
    return interval > 0 ? clamp(60.0 * rate / (interval * MIDI_CLOCK_PPQN), TEMPO_MIN_BPM, TEMPO_MAX_BPM) : 0;
  }

 private:
  static constexpr int RING = MIDI_CLOCK_SPAN + 1;
  double newest() const noexcept { return times[(at + RING - 1) % RING]; }
  double rate = 48000;
  double times[RING] = {};
  int at = 0;
  int count = 0;
};

}  // namespace dsp
