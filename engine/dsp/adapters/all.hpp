/** Every uniform module (Module.hpp), and Modules, the list of them, for code that walks them all. */
#pragma once

#include "amp.mixer.hpp"
#include "amp.pan-pair.hpp"
#include "amp.pan-trio.hpp"
#include "amp.vca.hpp"
#include "env.envelope.hpp"
#include "filter.morph.hpp"
#include "fx.chorus-ensemble.hpp"
#include "fx.crossover-split.hpp"
#include "fx.distortion.hpp"
#include "fx.eq-balance.hpp"
#include "fx.limiter.hpp"
#include "fx.multi-reverb.hpp"
#include "fx.rotary-speaker.hpp"
#include "fx.soft-saturator.hpp"
#include "fx.warp-chorus.hpp"
#include "fx.window-delay.hpp"
#include "mod.aftertouch.hpp"
#include "mod.duck.hpp"
#include "mod.keytrack.hpp"
#include "mod.lfo.hpp"
#include "mod.pabfo.hpp"
#include "mod.random.hpp"
#include "mod.velocity.hpp"
#include "mod.vibrato.hpp"
#include "mod.voice-values.hpp"
#include "mod.wheel.hpp"
#include "noise.coloured-noise.hpp"
#include "osc.cross-mod.hpp"
#include "osc.custom-wavetable.hpp"
#include "osc.fm-operators.hpp"
#include "osc.hax.hpp"
#include "osc.sync.hpp"
#include "osc.wavetable.hpp"
#include "util.phase-meter.hpp"
#include "util.scope.hpp"
#include "util.spectrum-strip.hpp"
#include "util.spectrum-trace.hpp"
#include "util.tuner.hpp"
#include "util.tunnel.hpp"
#include "util.voice-scope.hpp"
#include "util.waterfall.hpp"

namespace dsp {
namespace adapter {

template <class... M>
struct ModuleList {};

using Modules = ModuleList<AmpMixer, AmpPanPair, AmpPanTrio, AmpVca, EnvEnvelope, FilterMorph, FxChorusEnsemble, FxCrossoverSplit, FxDistortion, FxEqBalance, FxLimiter,
                           FxMultiReverb, FxRotarySpeaker, FxSoftSaturator, FxWarpChorus, FxWindowDelay, ModAftertouch, ModDuck, ModKeytrack, ModLfo, ModPabfo, ModRandom, ModVelocity, ModVibrato, ModVoiceValues, ModWheel, NoiseColouredNoise, OscCrossMod, OscCustomWavetable, OscFmOperators, OscHax, OscSync, OscWavetable, UtilPhaseMeter, UtilScope, UtilSpectrumStrip, UtilSpectrumTrace, UtilTuner, UtilTunnel, UtilVoiceScope, UtilWaterfall>;

}  // namespace adapter
}  // namespace dsp
