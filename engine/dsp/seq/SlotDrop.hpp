/**
 * Slot Drop: a drum sequencer on an eight by eight board. A slot holds a hit or nothing; a track is one line of
 * slots and plays one note on one MIDI channel, and the eight tracks step together, eight steps to a bar. The clock
 * is the step sequencer's: the host asks how far it may render before the next event, renders that far, and lets the
 * event fire, so a step never waits for a block boundary.
 *
 * The board is kept by position (row 0 the bottom row, column 0 the left one) and never moves. Axis and Direction say
 * how it is read:
 *   Axis Columns — track t is column t, and the steps run up it (Direction Forward: bottom to top) or down it.
 *   Axis Rows    — track t is row t counted from the top, and the steps run along it (Forward: left to right) or back.
 * Both are read at each step, so a change lands at the next step.
 *
 * Run      — on starts the bar from its first step at once; off releases whatever is sounding and rewinds.
 * Tempo    — 30..300 BPM; a bar is four beats, so a step is an eighth of it.
 * A track's Note (0..127), Channel (1..16) and Mute are read as its hit is struck.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "../note/NoteSink.hpp"
#include "../util/math.hpp"

namespace dsp {

/** The board's side: eight tracks by eight steps. */
constexpr int SLOT_DROP_SIZE = 8;
/** Each track's note as the block starts: kick, snare, closed hat, open hat, two toms, and B1 and B2. */
constexpr int SLOT_DROP_NOTES[SLOT_DROP_SIZE] = {36, 38, 42, 46, 45, 48, 60, 61};
constexpr int SLOT_DROP_CHANNEL = 10;

class SlotDrop {
 public:
  SlotDrop() noexcept {
    for (int t = 0; t < SLOT_DROP_SIZE; t++) {
      notes[t] = SLOT_DROP_NOTES[t];
      channels[t] = SLOT_DROP_CHANNEL;
    }
  }

  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    reset();
  }

  /** Stopped and rewound, nothing sounding (no note-offs are sent: a panic). The settings and board are kept. */
  void reset() noexcept {
    running = false;
    step = 0;
    untilGateOff = 0;
    untilNextStep = 0;
    gateOpen = false;
    std::fill(std::begin(sounding), std::end(sounding), -1);
  }

  /** run 0/1, tempo BPM, direction 0 forward / 1 backward, axis 0 columns / 1 rows. */
  void setParams(double run, double tempo, double direction, double axis) noexcept {
    this->run = run >= 0.5;
    this->tempo = clamp(tempo, 30, 300);
    backward = direction >= 0.5;
    rows = axis >= 0.5;
  }

  void setTrackNote(int track, double note) noexcept {
    if (track >= 0 && track < SLOT_DROP_SIZE) notes[track] = static_cast<int>(clamp(roundHalfUp(note), 0, 127));
  }

  void setTrackChannel(int track, double channel) noexcept {
    if (track >= 0 && track < SLOT_DROP_SIZE) channels[track] = static_cast<int>(clamp(roundHalfUp(channel), 1, 16));
  }

  void setTrackMute(int track, double mute) noexcept {
    if (track >= 0 && track < SLOT_DROP_SIZE) muted[track] = mute >= 0.5;
  }

  /** Put a hit in one slot, or take it out: `row` 0..7 from the bottom, `column` 0..7 from the left. */
  void setCell(int row, int column, double on) noexcept {
    if (row < 0 || row >= SLOT_DROP_SIZE || column < 0 || column >= SLOT_DROP_SIZE) return;
    grid[row * SLOT_DROP_SIZE + column] = on >= 0.5 ? 1 : 0;
  }

  /** The step being played, 0..7 in playing order, or -1 while stopped. */
  int currentStep() const noexcept { return running ? step : -1; }

  /**
   * Fire whatever is due now and say how many of the next `maxSamples` may be rendered before something else is due.
   * Called repeatedly across a block: the host renders the returned count, then calls again from there.
   */
  int advance(int maxSamples, NoteSink& sink) DSP_NONBLOCKING {
    if (run != running) {
      if (run) start(sink);
      else stop(sink);
    }
    if (!running) return maxSamples;

    if (gateOpen && untilGateOff <= 0) closeGate(sink);
    if (untilNextStep <= 0) {
      step++;
      beginStep(sink);
    }

    int n = untilNextStep;
    if (gateOpen && untilGateOff < n) n = untilGateOff;
    if (n > maxSamples) n = maxSamples;
    untilNextStep -= n;
    if (gateOpen) untilGateOff -= n;
    return n;
  }

 private:
  /** Every hit is struck at this velocity; the mixer sets the level. */
  static constexpr double HIT_VELOCITY = 0.8;
  /** A bar is four beats: at 120 BPM a bar is two seconds, and a step a quarter of a second. */
  static constexpr double BEATS_PER_BAR = 4;
  /** How much of its step a hit's note is held. */
  static constexpr double GATE = 0.5;

  double sampleRate = 48000;
  bool running = false;
  /** The step being played, in playing order. */
  int step = 0;
  int untilGateOff = 0;
  int untilNextStep = 0;
  bool gateOpen = false;
  /** The note sounding for each track, or -1: released by number, so a note change mid-step releases the right one. */
  std::int32_t sounding[SLOT_DROP_SIZE] = {};

  bool run = false;
  double tempo = 120;
  bool backward = false;
  bool rows = false;
  int notes[SLOT_DROP_SIZE] = {};
  int channels[SLOT_DROP_SIZE] = {};
  bool muted[SLOT_DROP_SIZE] = {};
  /** The board, [row * SLOT_DROP_SIZE + column], row 0 the bottom row; it starts empty. */
  std::uint8_t grid[SLOT_DROP_SIZE * SLOT_DROP_SIZE] = {};

  void start(NoteSink& sink) noexcept {
    running = true;
    step = 0;
    beginStep(sink);
  }

  void stop(NoteSink& sink) noexcept {
    if (gateOpen) closeGate(sink);
    reset();
  }

  /** Whether `track` has a hit on the step at `place` along it (the step's index once Direction is applied). */
  bool hit(int track, int place) const noexcept {
    const int row = rows ? SLOT_DROP_SIZE - 1 - track : place, column = rows ? place : track;
    return grid[row * SLOT_DROP_SIZE + column] == 1;
  }

  /** The step comes round: read the settings, size the step, strike every track's hit. */
  void beginStep(NoteSink& sink) noexcept {
    if (step >= SLOT_DROP_SIZE) step = 0;

    const double stepSeconds = (BEATS_PER_BAR * 60) / (tempo * SLOT_DROP_SIZE);
    const double stepLength = roundHalfUp(stepSeconds * sampleRate);
    const int length = static_cast<int>(stepLength > 1 ? stepLength : 1);
    untilNextStep = length;
    const double gateLength = roundHalfUp(length * GATE);
    untilGateOff = static_cast<int>(gateLength > 1 ? gateLength : 1);

    const int place = backward ? SLOT_DROP_SIZE - 1 - step : step;
    gateOpen = true;
    for (int track = 0; track < SLOT_DROP_SIZE; track++) {
      if (muted[track] || !hit(track, place)) continue;
      sounding[track] = notes[track];
      sink.noteOnChannel(channels[track], notes[track], HIT_VELOCITY);
    }
  }

  void closeGate(NoteSink& sink) noexcept {
    gateOpen = false;
    for (int track = 0; track < SLOT_DROP_SIZE; track++) {
      const int note = sounding[track];
      if (note < 0) continue;
      sounding[track] = -1;
      sink.noteOff(note);
    }
  }
};

}  // namespace dsp
