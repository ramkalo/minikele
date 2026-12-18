/**
 * TunnelCounter: what a tunnel display's block (util.tunnel) counts for the page, which spawns a shape for each new
 * count it reads (library/runtime/tunnel.js):
 *
 *   - peaks: the tops of its Spawn setting. A top is where the setting, having risen (and maybe stayed level since),
 *     starts to fall: its slope going from zero or above to below zero. An LFO routed into Spawn makes one top a cycle.
 *   - notes: the note-ons its voice was given.
 *
 * Each count wraps at WRAP, well inside a float's exact integers, so the page reads it exactly and counts on across
 * the wrap. No allocation; block rate.
 */
#pragma once

namespace dsp {

class TunnelCounter {
 public:
  /** Where a count goes back to 0. */
  static constexpr double WRAP = 1 << 20;
  /** How much the setting must move between two blocks to count as moving, so a setting at rest never counts. */
  static constexpr double STILL = 1e-9;

  void reset() noexcept {
    started = false;
    rising = false;
    last = 0;
    peakCount = 0;
    noteCount = 0;
  }

  /** The Spawn setting's value this block: a fall after a rise counts one top. The first value only starts it. */
  void spawn(double value) noexcept {
    if (!started) {
      started = true;
      last = value;
      return;
    }
    if (value > last + STILL) rising = true;
    else if (value < last - STILL) {
      if (rising) peakCount = next(peakCount);
      rising = false;
    }
    last = value;
  }

  /** A note-on. */
  void note() noexcept { noteCount = next(noteCount); }

  double peaks() const noexcept { return peakCount; }
  double notes() const noexcept { return noteCount; }

 private:
  static double next(double count) noexcept { return count + 1 >= WRAP ? 0 : count + 1; }

  bool started = false, rising = false;
  double last = 0, peakCount = 0, noteCount = 0;
};

}  // namespace dsp
