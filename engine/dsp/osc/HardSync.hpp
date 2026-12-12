/**
 * Hard sync's switch: passes a master oscillator's sync signal (osc/WavetableOscillator.hpp, Sync) on to the oscillators
 * it syncs.
 *
 * Sync — on or off. While on, the signal goes through as it is, so each synced oscillator starts its cycle over
 * whenever the master starts one; while off it passes nothing, and they run free.
 *
 * It runs before the synced oscillators render (the engine's ahead step). It keeps nothing between blocks but its
 * setting, and allocates nothing.
 */
#pragma once

#include "../util/math.hpp"

namespace dsp {

class HardSync {
 public:
  /** Sync, on at 0.5 and above. Block-rate. */
  void setParams(double sync) noexcept { on = sync >= 0.5; }

  /** Writes n samples of the sync signal into out from offset (overwriting): `in` while Sync is on, else nothing. Null in is nothing. */
  void process(const float* in, float* out, int offset, int n) const DSP_NONBLOCKING {
    for (int i = offset; i < offset + n; i++) out[i] = on && in ? in[i] : 0.0f;
  }

 private:
  bool on = false;
};

}  // namespace dsp
