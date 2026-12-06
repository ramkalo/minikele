/**
 * Gap Flight: a melody sequencer that plays a flight back as it was flown. A flight is a run of the Gap Flight game
 * (library/ui/gap-flight.js): a ball flown through barriers, each gap between two barriers taking the same time. What
 * it keeps is the flight's timeline, not steps on a grid:
 * - its **notes**, each struck at a moment (`at`, in gaps from the first) on a degree of the scale's seven, in one
 *   octave, placed by Tonic, Scale and Octave as the step sequencer's rows are. One note sounds at a time: a note
 *   sounds until the next one, shortened by Gate;
 * - its **path**, the ball's height all the way, GAP_FLIGHT_PATH heights a gap (0 the field's ceiling, 1 its floor).
 * Left alone it does not follow the tempo: a gap lasts as long as it took to fly (`gap` seconds). Speed and Sync
 * change how long a gap lasts, and so the whole flight with it: its notes, its path and its ball are all in gaps.
 *
 * Run      — on plays the flight from its start at once; off releases what is sounding and rewinds.
 * Length   — how many of the gaps are played, 0..512, always from the first, then round again; 0 plays nothing.
 * Tonic, Scale, Octave — where the seven degrees land (the step sequencer's).
 * Gate     — how much of the time to the next note a note sounds, 0.05..1.
 * Sync     — off, the flight plays as flown, Speed times as fast; on, a gap is a share of a bar at the tempo.
 * Speed    — 0..1, a slider's place. Sync off: GAP_FLIGHT_SPEED_RANGE to the power of 2·speed − 1 times as fast as
 *            flown (a quarter as fast at 0, as flown at 0.5, four times as fast at 1). Sync on: a gap is the nearest
 *            of GAP_FLIGHT_SYNC_BARS, in bars of four beats (a sixteenth of a bar at 0, two bars at 1).
 * Tempo    — 30..300 BPM; it matters only with Sync on.
 * Glide    — on bends the sounding note so its pitch follows the ball's height: a height is a place on the scale
 *            (GAP_FLIGHT_TOP at the ceiling to GAP_FLIGHT_BOTTOM at the floor, in degrees), and between two degrees the
 *            pitch runs straight from one's note to the other's. The bend goes to the sink for that note alone.
 *
 * The flight goes in whole (setSequence), as a KFO's take does. While a game is being flown the page says what the
 * ball does (flight): the block then sounds the notes it is told, bends them when Glide is on, and plays nothing of
 * its own. Either way it knows where the ball is (ball): how far across its gap, and how high.
 *
 * The clock is the step sequencer's: the host asks how far it may render before the next event, renders that far,
 * and lets the event fire, so a note never waits for a block boundary.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "../note/NoteSink.hpp"
#include "../util/math.hpp"
#include "StepSequencer.hpp"

namespace dsp {

/** The most gaps a flight holds, the most notes, and how many heights of its path a gap has. */
constexpr int GAP_FLIGHT_GAPS = 512;
constexpr int GAP_FLIGHT_NOTES = 4096;
constexpr int GAP_FLIGHT_PATH = 24;
/** How many numbers a flight starts with (setSequence): a gap's seconds, how many gaps, how many notes. */
constexpr int GAP_FLIGHT_HEADER = 3;
/** The most numbers a flight is. */
constexpr int GAP_FLIGHT_NUMBERS = GAP_FLIGHT_HEADER + 2 * GAP_FLIGHT_NOTES + GAP_FLIGHT_GAPS * GAP_FLIGHT_PATH;
/** The place on the scale, in degrees from the tonic, of the field's ceiling (height 0) and of its floor (height 1). */
constexpr double GAP_FLIGHT_TOP = 7, GAP_FLIGHT_BOTTOM = -1;
/** With Sync off, how many times as fast as flown a flight plays at Speed's top, and as slow at its bottom. */
constexpr double GAP_FLIGHT_SPEED_RANGE = 4;
/** With Sync on, what a gap is worth at each of Speed's steps, in bars of four beats. */
constexpr double GAP_FLIGHT_SYNC_BARS[] = {1.0 / 16, 1.0 / 8, 1.0 / 4, 1.0 / 2, 1, 2};
constexpr int GAP_FLIGHT_SYNC_STEPS = 6;
/** With Glide on and a note sounding, the pitch is set again at least this often, in samples. */
constexpr int GAP_FLIGHT_GLIDE_STEP = 64;

class GapFlight {
 public:
  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    gapLength = 0;
    retime();
    reset();
  }

  /** Stopped and rewound, nothing sounding (no note-off is sent: a panic). The settings and the flight are kept. */
  void reset() noexcept {
    running = false;
    flying = false;
    restart = false;
    strike = -1;
    time = 0;
    ahead = 0;
    cursor = 0;
    gateOpen = false;
    gateOffAt = 0;
    sounding = -1;
    soundingDegree = 0;
    bent = false;
    height = liveHeight;
  }

  /** run 0/1, tempo BPM, length 0..512 gaps, tonic 0..11, scale 0..3, octave 1..7, gate 0.05..1, glide 0/1, sync 0/1, speed 0..1. */
  void setParams(double run, double tempo, double length, double tonic, double scale, double octave, double gate, double glide, double sync, double speed) noexcept {
    this->run = run >= 0.5;
    this->tempo = clamp(tempo, 30, 300);
    this->sync = sync >= 0.5;
    this->speed = clamp(speed, 0, 1);
    retime();
    this->length = static_cast<int>(clamp(roundHalfUp(length), 0, GAP_FLIGHT_GAPS));
    this->tonic = static_cast<int>(clamp(roundHalfUp(tonic), 0, 11));
    this->scale = static_cast<int>(clamp(roundHalfUp(scale), 0, 3));
    this->octave = static_cast<int>(clamp(roundHalfUp(octave), 1, 7));
    this->gate = clamp(gate, 0.05, 1);
    this->glide = glide >= 0.5;
  }

  /**
   * The flight, as numbers: a gap's seconds, how many gaps, how many notes; then each note's `at` (gaps from the
   * first, in order) and degree (0..6); then each gap's GAP_FLIGHT_PATH heights (0..1), gap after gap. Numbers that
   * are missing leave what they would say empty: no notes, a level path. A flight being played starts again.
   */
  void setSequence(const float* data, int count) noexcept {
    gapSeconds = count > 0 && data[0] > 0 ? data[0] : 1;
    gaps = count > 1 ? static_cast<int>(clamp(roundHalfUp(data[1]), 0, GAP_FLIGHT_GAPS)) : 0;
    const int wanted = count > 2 ? static_cast<int>(clamp(roundHalfUp(data[2]), 0, GAP_FLIGHT_NOTES)) : 0;
    noteCount = std::max(0, std::min(wanted, (count - GAP_FLIGHT_HEADER) / 2));
    for (int i = 0; i < noteCount; i++) {
      noteAt[i] = std::max(0.0f, data[GAP_FLIGHT_HEADER + 2 * i]);
      noteDegree[i] = static_cast<std::uint8_t>(clamp(roundHalfUp(data[GAP_FLIGHT_HEADER + 2 * i + 1]), 0, SEQ_ROWS - 1));
    }
    const int from = GAP_FLIGHT_HEADER + 2 * wanted, heights = gaps * GAP_FLIGHT_PATH;
    for (int i = 0; i < heights; i++) path[i] = from + i < count ? static_cast<float>(clamp(data[from + i], 0, 1)) : 0.5f;
    restart = true;
    retime();
  }

  /**
   * What the ball of a game being flown does now: `flying` while a run is on (the block then plays nothing of its
   * own), the degree of a note just struck (`strike`, −1 for none), its height (0..1) and how far across its gap it
   * is (0..1). The note sounds until the next strike, or until the run ends.
   */
  void flight(bool flying, int strike, double height, double across) noexcept {
    liveFlying = flying;
    if (strike >= 0) this->strike = std::min(strike, SEQ_ROWS - 1);
    liveHeight = clamp(height, 0, 1);
    liveAcross = clamp(across, 0, 1);
  }

  /**
   * The host has rendered `n` of the samples advance() last said it may: advance() counts them as played the moment it
   * returns, and this is how the block knows where the sound is meanwhile (currentStep, ball).
   */
  void rendered(int n) noexcept { ahead = std::max(0, ahead - n); }

  /** The gap being played, or −1 while stopped, flown, or with nothing to play. */
  int currentStep() const noexcept { return playing() ? static_cast<int>(heard() / gapSamples()) : -1; }

  /** Where the ball is: how far across its gap (0..1) and how high (0 the ceiling, 1 the floor). False with no ball: stopped, and no game flown. */
  bool ball(double& across, double& high) const noexcept {
    if (flying) { across = liveAcross; high = height; return true; }
    if (!playing()) return false;
    const double at = heard() / gapSamples();
    across = at - std::floor(at);
    high = heightAt(at);
    return true;
  }

  /**
   * Fire whatever is due now and say how many of the next `maxSamples` may be rendered before something else is due.
   * Called repeatedly across a block: the host renders the returned count, then calls again from there.
   */
  int advance(int maxSamples, NoteSink& sink) DSP_NONBLOCKING {
    // Asked again before all it handed out was rendered (a setting changed): what was not rendered is not played yet.
    time -= ahead;
    ahead = 0;
    if (liveFlying != flying) {
      closeGate(sink);
      flying = liveFlying;
      height = liveHeight;
      strike = flying ? strike : -1;
      running = false;
    }
    if (flying) return advanceFlown(maxSamples, sink);
    if (run != running || restart) {
      closeGate(sink);
      running = run;
      restart = false;
      time = 0;
      ahead = 0;
      cursor = 0;
    }
    if (!running || played() <= 0) return maxSamples;

    const double loop = played() * gapSamples();
    if (gateOpen && time >= gateOffAt) closeGate(sink);
    if (time >= loop) {
      time = 0;
      cursor = 0;
    }
    while (cursor < noteCount && noteAt[cursor] < played() && onAt(cursor) <= time) {
      const double next = cursor + 1 < noteCount && noteAt[cursor + 1] < played() ? onAt(cursor + 1) : loop;
      strikeNote(noteDegree[cursor], sink);
      gateOffAt = onAt(cursor) + std::max(1.0, roundHalfUp((next - onAt(cursor)) * gate));
      cursor++;
    }
    bend(heightAt(time / gapSamples()), sink);

    double until = loop;
    if (cursor < noteCount && noteAt[cursor] < played()) until = std::min(until, onAt(cursor));
    if (gateOpen) until = std::min(until, gateOffAt);
    int n = static_cast<int>(clamp(until - time, 1, maxSamples));
    if (glide && gateOpen) n = std::min(n, GAP_FLIGHT_GLIDE_STEP);
    time += n;
    ahead = n;
    return n;
  }

 private:
  /** Every note is struck at this velocity; the mixer sets the level. */
  static constexpr double STRIKE_VELOCITY = 0.8;
  /** How fast the height the pitch follows closes on the flown ball's, which the page says a frame at a time: seconds to go most of the way. */
  static constexpr double LIVE_SMOOTHING = 0.015;

  double sampleRate = 48000;
  bool running = false;
  /** While a game is flown: what the page last said, and what the block has taken up. */
  bool liveFlying = false, flying = false;
  int strike = -1;
  double liveHeight = 0.5, liveAcross = 0, height = 0.5;
  bool restart = false;
  /** Where the flight is, in samples from its start, as of the samples advance() last handed out; how many of those are not rendered yet; and the next note to strike. */
  double time = 0;
  int ahead = 0;
  int cursor = 0;
  bool gateOpen = false;
  double gateOffAt = 0;
  /** The note sounding, or −1, and its degree: released by number, so a tonic change mid-note releases the right one. */
  std::int32_t sounding = -1;
  int soundingDegree = 0;
  /** Whether the sounding note is bent off its own pitch. */
  bool bent = false;

  bool run = false;
  int length = 0;
  int tonic = 0;
  int scale = 0;
  int octave = 4;
  double gate = 0.5;
  bool glide = false;
  double tempo = 120;
  bool sync = false;
  double speed = 0.5;

  /** A gap's length now, in samples: the flight's own, by Speed, or with Sync a share of a bar at the tempo. */
  double gapLength = 0;
  double gapSeconds = 1;
  int gaps = 0;
  int noteCount = 0;
  float noteAt[GAP_FLIGHT_NOTES] = {};
  std::uint8_t noteDegree[GAP_FLIGHT_NOTES] = {};
  float path[GAP_FLIGHT_GAPS * GAP_FLIGHT_PATH] = {};

  double gapSamples() const noexcept { return gapLength; }

  /**
   * Works out a gap's length again (Sync, Speed, the tempo or the flight changed). A flight being played keeps its
   * place: where it is, and when its note ends, are moved to the same share of the new gap.
   */
  void retime() noexcept {
    const double bars = GAP_FLIGHT_SYNC_BARS[static_cast<int>(clamp(roundHalfUp(speed * (GAP_FLIGHT_SYNC_STEPS - 1)), 0, GAP_FLIGHT_SYNC_STEPS - 1))];
    const double seconds = sync ? bars * 4 * 60 / tempo : gapSeconds / std::pow(GAP_FLIGHT_SPEED_RANGE, 2 * speed - 1);
    const double length = std::max(1.0, roundHalfUp(seconds * sampleRate));
    if (gapLength > 0 && length != gapLength) {
      const double scale = length / gapLength;
      time = roundHalfUp(heard() * scale);
      ahead = 0;
      gateOffAt = roundHalfUp(gateOffAt * scale);
    }
    gapLength = length;
  }
  /** How many gaps are played: Length, within the flight. */
  int played() const noexcept { return std::min(length, gaps); }
  bool playing() const noexcept { return running && !flying && played() > 0; }
  /** Where the sound is in the flight, in samples from its start. */
  double heard() const noexcept { return std::max(0.0, time - ahead); }
  /** The sample a note is struck on. */
  double onAt(int note) const noexcept { return roundHalfUp(noteAt[note] * gapSamples()); }

  /** The path's height `at` gaps into the flight, straight between its heights; the last one holds to the flight's end. */
  double heightAt(double at) const noexcept {
    const int count = gaps * GAP_FLIGHT_PATH;
    if (count <= 0) return 0.5;
    const double place = clamp(at * GAP_FLIGHT_PATH, 0, count - 1);
    const int low = static_cast<int>(place), high = std::min(count - 1, low + 1);
    return path[low] + (path[high] - path[low]) * (place - low);
  }

  /** A degree's semitones from the tonic; degree 7 is the tonic an octave up, −1 the seventh below it. */
  double semitones(int degree) const noexcept {
    const int up = degree >= 0 ? degree / SEQ_ROWS : -((SEQ_ROWS - 1 - degree) / SEQ_ROWS);
    return 12.0 * up + SCALE_INTERVALS[scale][degree - up * SEQ_ROWS];
  }

  /** The pitch a height reads as, in semitones from the tonic: its place on the scale, straight between two degrees' notes. */
  double pitchAt(double high) const noexcept {
    const double place = GAP_FLIGHT_TOP + (GAP_FLIGHT_BOTTOM - GAP_FLIGHT_TOP) * clamp(high, 0, 1);
    const double under = std::floor(place);
    const int degree = static_cast<int>(under);
    return semitones(degree) + (semitones(degree + 1) - semitones(degree)) * (place - under);
  }

  /** While a game is flown: the notes the page strikes, and the pitch following the ball. */
  int advanceFlown(int maxSamples, NoteSink& sink) noexcept {
    if (strike >= 0) {
      strikeNote(strike, sink);
      strike = -1;
    }
    const int n = glide && gateOpen ? std::min(maxSamples, GAP_FLIGHT_GLIDE_STEP) : maxSamples;
    height += (liveHeight - height) * (glide && gateOpen ? 1 - std::exp(-n / (LIVE_SMOOTHING * sampleRate)) : 1);
    bend(height, sink);
    return n;
  }

  /** Strikes a degree's note, the one sounding let go first. */
  void strikeNote(int degree, NoteSink& sink) noexcept {
    closeGate(sink);
    // MIDI: C4 is 60, so octave 4 puts the tonic at 12 * (4 + 1) + its pitch class.
    const int note = 12 * (octave + 1) + tonic + SCALE_INTERVALS[scale][degree];
    gateOpen = true;
    sounding = note;
    soundingDegree = degree;
    bent = false;
    sink.noteOn(note, STRIKE_VELOCITY);
  }

  /** With Glide on, bends the sounding note to the pitch `high` reads as; turned off under a note, the note goes back to its own pitch. */
  void bend(double high, NoteSink& sink) noexcept {
    if (!gateOpen || sounding < 0 || (!glide && !bent)) return;
    sink.noteBend(sounding, glide ? pitchAt(high) - semitones(soundingDegree) : 0);
    bent = glide;
  }

  void closeGate(NoteSink& sink) noexcept {
    if (!gateOpen) return;
    gateOpen = false;
    if (sounding < 0) return;
    const int note = sounding;
    sounding = -1;
    sink.noteOff(note);
  }
};

}  // namespace dsp
