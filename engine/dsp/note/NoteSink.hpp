/**
 * Where a note block's notes go: a voice allocator, or the next note block. The arpeggiator and the step sequencer
 * call it as their clock fires. A note block whose notes carry a MIDI channel (Slot Drop) strikes them with
 * noteOnChannel; a sink that has no use for the channel leaves it as it is, and the note plays as any other. A note
 * block that moves its own notes' pitch (Gap Flight's Glide) bends them with noteBend; a sink that cannot bend leaves
 * the note at its pitch.
 */
#pragma once

namespace dsp {

class NoteSink {
 public:
  virtual ~NoteSink() = default;
  virtual void noteOn(int note, double velocity) noexcept = 0;
  /** A note-on on `channel` (1..16). */
  virtual void noteOnChannel(int channel, int note, double velocity) noexcept {
    (void)channel;
    noteOn(note, velocity);
  }
  virtual void noteOff(int note) noexcept = 0;
  /** Moves the pitch of the sounding `note` by `semitones` from its own (0: back to it), until its next note-on. */
  virtual void noteBend(int note, double semitones) noexcept {
    (void)note;
    (void)semitones;
  }
};

}  // namespace dsp
