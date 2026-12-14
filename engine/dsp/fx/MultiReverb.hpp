/**
 * The reverb: four characters behind one shared 24 dB/oct Crossover high-pass on the wet feed and one Mix crossfade:
 *
 *   - Spring (0): warm transducer saturation, high surf-drip dispersion (~4.5 kHz) on both input and in-loop scaling
 *     with Length, 2 or 4 asymmetrically spread static springs (30–80 ms via Size, 0–5% cross-coupling, 4–6 kHz
 *     sliding loop damping, clean linear decay), hit-driven pitch sag, and 70% L/R stereo panning.
 *   - Plate (1): true-stereo Crossover feed, 0–10 ms Length-coupled pre-delay, 6 kHz input LPF, Size-scaled warm tube
 *     soft-clipping, lightly scaled stereo 4-stage high-diffusion input diffusers, Dattorro figure-8 dual-loop tank
 *     with subtle Diffuser-1 de-ringing, Size-driven 5–10 kHz airy high-shelf loop damping, and binary 5-tap mirrored
 *     or 7-tap asymmetric wide stereo readout.
 *   - Room (2, default): true-stereo Crossover feed, Length-coupled stereo pre-delay (0..25 ms ceiling, default 15 ms),
 *     asymmetric dual-source 1.6×1.3×1.0 shoebox (1..69 m ceiling height) shifting from close-mic'd to mid-room with
 *     Size, 24 natural true-stereo cross-fed image-source early reflections with light chamber/hall ER diffusion,
 *     parallel/hybrid feed into an 8-line Householder FDN with in-loop diffusion only (preserving huge discrete slap at
 *     large Size), sub-threshold 4-pair pitch-preserving micro-modulation, stone-cathedral bright high-shelf (~9 kHz) +
 *     clean low-shelf (~140 Hz) + DC blocker, and Size-coupled late-tail stereo width.
 *   - Oort (3): true-stereo Crossover feed, 60 ms stereo pre-delay, Size-scaled stereo 6-stage bloom diffusers (60–300 ms,
 *     Bloom-controlled density) into an 8-line Householder FDN (150–500 ms via Size) with in-loop vapor allpasses,
 *     4-pair pitch-preserving symmetric slow modulation (Length-driven, Modulation-controlled), Size-coupled 6–10 kHz
 *     air low-pass + static 100 Hz low-shelf, 3 s → 60 s (70%) → sub-infinite (~200 s) Length curve, and linear RMS
 *     tank energy stabilization so new notes bloom cleanly into the cloud without clipping.
 *
 * Crossover: L + R summed to mono goes through two cascaded Butterworth high-pass stages (24 dB/oct) before anything
 * reverberates. The dry signal is untouched.
 * Mix: dry · cos(mix · π/2) + wet · sin(mix · π/2) · WET_BOOST · WET_GAIN (util/wetDry.hpp).
 *
 * Every line for all four modes is allocated once in prepare() for the largest size and never resized; setParams is
 * block-rate and does nothing for a setting that did not change.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "../util/math.hpp"
#include "../util/svf.hpp"
#include "../util/wetDry.hpp"

namespace dsp {

class MultiReverb {
 public:
  enum Type : int { Spring = 0, Plate = 1, Room = 2, Oort = 3 };
  static constexpr int TYPE_COUNT = 4;

  static constexpr double SIZE_MIN_M = 1;
  static constexpr double SIZE_MAX_M = 69;
  static constexpr double LENGTH_MIN_S = 0.1;
  static constexpr double LENGTH_MAX_S = 10;
  static constexpr double CROSSOVER_MIN_HZ = 80;
  static constexpr double CROSSOVER_MAX_HZ = 2000;
  /** The speed of sound, m/s. */
  static constexpr double SPEED_OF_SOUND = 343;
  /** The room's length, width and height as multiples of Size (the height). */
  static constexpr double ROOM_SHAPE[3] = {1.6, 1.3, 1.0};
  /** Asymmetric dual-source (L/R) and listener placements for close-mic'd (small Size) and mid-room (large Size). */
  static constexpr double ROOM_CLOSE_SRC[2][3] = {{0.40, 0.43, 0.46}, {0.42, 0.54, 0.47}};
  static constexpr double ROOM_CLOSE_LIS[3] = {0.44, 0.48, 0.49};
  static constexpr double ROOM_MID_SRC[2][3] = {{0.28, 0.36, 0.44}, {0.31, 0.65, 0.45}};
  static constexpr double ROOM_MID_LIS[3] = {0.58, 0.53, 0.48};
  static constexpr double ROOM_PRE_MIN_MS = 0.0;
  static constexpr double ROOM_PRE_MAX_MS = 25.0;
  /** Image sources of the first and second order: 6 + 18. */
  static constexpr int TAPS = 24;
  static constexpr int LINES = 8;

  MultiReverb() { buildTaps(); }

  void prepare(double sampleRate) {
    this->sampleRate = sampleRate;
    const double ms = sampleRate / 1000.0;

    // Room buffers (true-stereo pre-delay up to 25 ms, dual ER lines + light chamber/hall ER diffusers, 8-line FDN + in-loop diffusers)
    const std::size_t roomPreSize = static_cast<std::size_t>(std::ceil(ROOM_PRE_MAX_MS * ms) + 4);
    double longest = 0;
    for (int p = 0; p < 2; p++)
      for (int c = 0; c < 2; c++)
        for (const Tap& t : roomTaps[p][c]) longest = std::max(longest, t.secondsPerMeter);
    const std::size_t erSize = static_cast<std::size_t>(std::ceil(longest * SIZE_MAX_M * sampleRate) + 4);
    for (int c = 0; c < 2; c++) {
      roomPreDel[c].assign(roomPreSize, 0.0f);
      erLine[c].assign(erSize, 0.0f);
      for (int i = 0; i < ROOM_ER_APS; i++) {
        roomErApLen[c][i] = std::max(1, static_cast<int>(std::round(ROOM_ER_AP_MS[c][i] * ms)));
        roomErAp[c][i].assign(static_cast<std::size_t>(roomErApLen[c][i] + 4), 0.0f);
      }
    }
    const double lineMost = tailSeconds(SIZE_MAX_M) * LINE_RATIO[LINES - 1] + (ROOM_MOD_MAX_MS + 2.0) / 1000.0;
    for (int i = 0; i < LINES; i++) {
      tail[i].assign(static_cast<std::size_t>(std::ceil(lineMost * sampleRate) + 4), 0.0f);
      roomLoopApLen[i] = std::max(1, static_cast<int>(std::round(ROOM_LOOP_AP_MS[i] * ms)));
      roomLoopAp[i].assign(static_cast<std::size_t>(roomLoopApLen[i] + 4), 0.0f);
      roomLfoInc[i] = (2.0 * PI * ROOM_LFO_HZ[i]) / sampleRate;
    }
    roomDampCoef = 1.0 - std::exp((-2.0 * PI * ROOM_DAMP_HZ) / sampleRate);
    roomLowCoef = 1.0 - std::exp((-2.0 * PI * ROOM_LOW_SHELF_HZ) / sampleRate);

    // Spring buffers (up to 4 springs: 2 per side, 30..80 ms + sag headroom; high surf-drip input & in-loop allpasses)
    for (int i = 0; i < SPRING_IN_APS; i++) {
      springInApLen[i] = std::max(1, static_cast<int>(std::round(SPRING_IN_AP_MS[i] * ms)));
      springInAp[i].assign(static_cast<std::size_t>(springInApLen[i] + 4), 0.0f);
    }
    for (int s = 0; s < SPRING_MAX_LINES; s++) {
      springLine[s].assign(static_cast<std::size_t>(std::ceil((SPRING_MAX_MS_CEIL + SPRING_SAG_MAX_MS + 2.0) * ms) + 4), 0.0f);
      for (int i = 0; i < SPRING_LOOP_APS; i++) {
        springLoopApLen[i] = std::max(1, static_cast<int>(std::round(SPRING_LOOP_AP_MS[i] * ms)));
        springLoopAp[s][i].assign(static_cast<std::size_t>(springLoopApLen[i] + 4), 0.0f);
      }
    }
    springSagAtk = 1.0 - std::exp(-1.0 / (0.0015 * sampleRate));
    springSagRel = 1.0 - std::exp(-1.0 / (0.085 * sampleRate));

    // Plate buffers (true-stereo pre-delay up to 10 ms, stereo 4-stage input diffuser, figure-8 dual-loop tank)
    const std::size_t preSize = static_cast<std::size_t>(std::ceil(PLATE_PRE_MAX_MS * ms) + 4);
    for (int c = 0; c < 2; c++) {
      platePreDel[c].assign(preSize, 0.0f);
      for (int i = 0; i < PLATE_IN_APS; i++) {
        plateInAp[c][i].assign(static_cast<std::size_t>(std::ceil(PLATE_IN_AP_MS[c][i] * PLATE_IN_SCALE_MAX * ms) + 4), 0.0f);
      }
    }
    for (int h = 0; h < 2; h++) {
      plateAp1[h].assign(static_cast<std::size_t>(std::ceil((PLATE_AP1_MS[h] * PLATE_SCALE_MAX + PLATE_MOD_MS + 1.0) * ms) + 4), 0.0f);
      plateDel1[h].assign(static_cast<std::size_t>(std::ceil(PLATE_DEL1_MS[h] * PLATE_SCALE_MAX * ms) + 4), 0.0f);
      plateAp2[h].assign(static_cast<std::size_t>(std::ceil(PLATE_AP2_MS[h] * PLATE_SCALE_MAX * ms) + 4), 0.0f);
      plateDel2[h].assign(static_cast<std::size_t>(std::ceil(PLATE_DEL2_MS[h] * PLATE_SCALE_MAX * ms) + 4), 0.0f);
    }
    plateInLpCoef = 1.0 - std::exp((-2.0 * PI * PLATE_IN_LP_HZ) / sampleRate);
    plateDampCoef = 1.0 - std::exp((-2.0 * PI * PLATE_DAMP_MIN_HZ) / sampleRate);
    plateLfoInc[0] = (2.0 * PI * 0.67) / sampleRate;
    plateLfoInc[1] = (2.0 * PI * 0.93) / sampleRate;

    // Oort buffers (true-stereo 60 ms pre-delay, 60..300 ms stereo bloom diffusers, 150..500 ms 8-line FDN + in-loop vapor APs)
    oortPreLen = std::max(1, static_cast<int>(std::round(OORT_PRE_DELAY_MS * ms)));
    for (int c = 0; c < 2; c++) {
      oortPreDel[c].assign(static_cast<std::size_t>(oortPreLen + 4), 0.0f);
      for (int i = 0; i < OORT_IN_APS; i++) {
        oortInAp[c][i].assign(static_cast<std::size_t>(std::ceil(OORT_IN_AP_MS[c][i] * OORT_IN_SCALE_MAX * ms) + 4), 0.0f);
      }
    }
    for (int i = 0; i < LINES; i++) {
      oortLoopApLen[i] = std::max(1, static_cast<int>(std::round(OORT_LOOP_AP_MS[i] * ms)));
      oortLoopAp[i].assign(static_cast<std::size_t>(oortLoopApLen[i] + 4), 0.0f);
      oortLine[i].assign(static_cast<std::size_t>(std::ceil((OORT_LINE_MAX_MS[i] + OORT_MOD_MAX_MS + 2.0) * ms) + 4), 0.0f);
      oortLfoInc[i] = (2.0 * PI * OORT_LFO_HZ[i]) / sampleRate;
    }
    oortAirCoef = 1.0 - std::exp((-2.0 * PI * OORT_AIR_MIN_HZ) / sampleRate);
    oortLowCoef = 1.0 - std::exp((-2.0 * PI * OORT_LOW_SHELF_HZ) / sampleRate);
    oortEnvCoef = 1.0 - std::exp(-1.0 / (0.05 * sampleRate));
    fadeStep = 1.0 / std::max(1.0, 0.015 * sampleRate);

    lastSize = lastLength = lastCrossover = -1;
    lastType = -1;
    lastSprings = -1;
    lastPlateTaps = -1;
    lastOortMod = -1;
    lastOortBloom = -1;
    lastRoomPreDelay = -1;
    activeType = Room;
    activeSprings = 2;
    activePlateTaps = 7;
    fresh = true;
    reset();
  }

  void reset() noexcept {
    resetRoom();
    resetSpring();
    resetPlate();
    resetOort();
    for (auto& s : highPass) s.reset();
    fade = 1.0;
  }

  /** The settings, block-rate: Size in m (1..69), Length in s (0.1..10), Crossover in Hz (80..2000), Type (0..3), Springs (0=2, 1=4), PlateTaps (0=5, 1=7), OortMod (0..1), OortBloom (0..1), RoomPreDelay in ms (0..25). */
  void setParams(double size, double length, double crossover, double type = Room, double springs = 0, double plateTaps = 1,
                 double oortMod = 0.4, double oortBloom = 0.75, double roomPreDelay = 15.0) noexcept {
    const int t = static_cast<int>(clamp(std::floor(type + 0.5), 0.0, static_cast<double>(TYPE_COUNT - 1)));
    const int sp = springs >= 0.5 ? 4 : 2;
    const int pt = plateTaps >= 0.5 ? 7 : 5;
    const double om = clamp(oortMod, 0.0, 1.0);
    const double ob = clamp(oortBloom, 0.0, 1.0);
    const double rpd = clamp(roomPreDelay, ROOM_PRE_MIN_MS, ROOM_PRE_MAX_MS);
    const bool typeChanged = t != lastType;
    const bool springsChanged = sp != lastSprings;
    const bool oortModChanged = om != lastOortMod;
    const bool oortBloomChanged = ob != lastOortBloom;
    const bool roomPreChanged = rpd != lastRoomPreDelay;
    if (typeChanged) {
      lastType = t;
      activeType = t;
      if (!fresh) {
        if (t == Spring) resetSpring();
        else if (t == Plate) resetPlate();
        else if (t == Room) resetRoom();
        else resetOort();
        fade = 0.0;
      }
    }
    if (springsChanged) {
      lastSprings = sp;
      if (!fresh && sp < activeSprings) clearSpringPair(1);
      activeSprings = sp;
    }
    if (pt != lastPlateTaps) {
      lastPlateTaps = pt;
      activePlateTaps = pt;
    }
    if (oortBloomChanged) {
      lastOortBloom = ob;
      oortBloomG = OORT_BLOOM_G_MIN + (OORT_BLOOM_G_MAX - OORT_BLOOM_G_MIN) * ob;
    }

    const bool sizeChanged = size != lastSize || typeChanged;
    const bool lengthChanged = length != lastLength || typeChanged || springsChanged || roomPreChanged;
    const double s = clamp(size, SIZE_MIN_M, SIZE_MAX_M);
    const double l = clamp(length, LENGTH_MIN_S, LENGTH_MAX_S);
    const double sNorm = std::log(s / SIZE_MIN_M) / std::log(SIZE_MAX_M / SIZE_MIN_M);
    const double lNorm = std::log(l / LENGTH_MIN_S) / std::log(LENGTH_MAX_S / LENGTH_MIN_S);

    if (sizeChanged) {
      lastSize = size;
      // Room targets: close-mic'd at small Size -> mid-room quickly as Size grows; Size-coupled late-tail width
      const double posBlend = roomPlacementBlend(sNorm);
      for (int c = 0; c < 2; c++) {
        for (int i = 0; i < TAPS; i++) {
          const Tap& a = roomTaps[0][c][i];
          const Tap& b = roomTaps[1][c][i];
          const double spm = a.secondsPerMeter + (b.secondsPerMeter - a.secondsPerMeter) * posBlend;
          tapTarget[c][i] = static_cast<float>(clampLen(std::round(spm * s * sampleRate), erLine[c].size()));
          tapBaseGain[c][i] = static_cast<float>(a.gain + (b.gain - a.gain) * posBlend);
          tapPanL[c][i] = static_cast<float>(a.left + (b.left - a.left) * posBlend);
          tapPanR[c][i] = static_cast<float>(a.right + (b.right - a.right) * posBlend);
        }
      }
      const double ms = sampleRate / 1000.0;
      const double roomModGuard = std::ceil(ROOM_MOD_MAX_MS * ms) + 2;
      const double base = tailSeconds(s) * sampleRate;
      for (int i = 0; i < LINES; i++) {
        const double maxLen = static_cast<double>(tail[i].size()) - roomModGuard - 3;
        lineTarget[i] = static_cast<float>(clamp(std::round(base * LINE_RATIO[i]), roomModGuard + 1, maxLen));
      }
      roomTailWidth = ROOM_WIDTH_MIN + (1.0 - ROOM_WIDTH_MIN) * std::pow(sNorm, 0.7);

      // Spring targets: 30..80 ms asymmetric spread, 0..5% cross-coupling, 4..6 kHz sliding damping, hit-driven pitch sag
      const double sagHeadroom = std::ceil(SPRING_SAG_MAX_MS * ms) + 2;
      for (int i = 0; i < SPRING_MAX_LINES; i++) {
        const double lenMs = SPRING_MIN_MS[i] + (SPRING_MAX_MS[i] - SPRING_MIN_MS[i]) * sNorm;
        const double maxLen = static_cast<double>(springLine[i].size()) - sagHeadroom - 3;
        springTarget[i] = static_cast<float>(clamp(lenMs * ms, 1.0, maxLen));
      }
      const double dampHz = SPRING_DAMP_MIN_HZ + (SPRING_DAMP_MAX_HZ - SPRING_DAMP_MIN_HZ) * sNorm;
      springLpCoef = 1.0 - std::exp((-2.0 * PI * dampHz) / sampleRate);
      springCoupSin = SPRING_COUP_MAX * sNorm;
      springCoupCos = std::sqrt(1.0 - springCoupSin * springCoupSin);
      springSagMaxSamples = (SPRING_SAG_MIN_MS + (SPRING_SAG_MAX_MS - SPRING_SAG_MIN_MS) * sNorm) * ms;

      // Plate targets: lightly scaled stereo input diffusion, 0.55..1.5x figure-8 tank, Size-scaled tube drive & 5..10 kHz airy high-shelf
      const double pInScale = PLATE_IN_SCALE_MIN + (PLATE_IN_SCALE_MAX - PLATE_IN_SCALE_MIN) * sNorm;
      for (int c = 0; c < 2; c++) {
        for (int i = 0; i < PLATE_IN_APS; i++) {
          plateInApLen[c][i] = static_cast<int>(clampLen(std::round(PLATE_IN_AP_MS[c][i] * pInScale * ms), plateInAp[c][i].size()));
        }
      }
      const double pScale = PLATE_SCALE_MIN + (PLATE_SCALE_MAX - PLATE_SCALE_MIN) * sNorm;
      for (int h = 0; h < 2; h++) {
        plateAp1Base[h] = static_cast<float>(clampLen(PLATE_AP1_MS[h] * pScale * ms, plateAp1[h].size() - static_cast<std::size_t>(std::ceil(PLATE_MOD_MS * ms)) - 2));
        plateDel1Target[h] = static_cast<float>(clampLen(std::round(PLATE_DEL1_MS[h] * pScale * ms), plateDel1[h].size()));
        plateAp2Len[h] = static_cast<int>(clampLen(std::round(PLATE_AP2_MS[h] * pScale * ms), plateAp2[h].size()));
        plateDel2Target[h] = static_cast<float>(clampLen(std::round(PLATE_DEL2_MS[h] * pScale * ms), plateDel2[h].size()));
      }
      plateDrive = PLATE_DRIVE_MIN + (PLATE_DRIVE_MAX - PLATE_DRIVE_MIN) * sNorm;
      const double plateDampHz = PLATE_DAMP_MIN_HZ + (PLATE_DAMP_MAX_HZ - PLATE_DAMP_MIN_HZ) * sNorm;
      plateDampCoef = 1.0 - std::exp((-2.0 * PI * plateDampHz) / sampleRate);

      // Oort targets: 60..300 ms stereo bloom diffusers, 150..500 ms tank lines, 6..10 kHz sliding air LP
      const double oInScale = OORT_IN_SCALE_MIN + (OORT_IN_SCALE_MAX - OORT_IN_SCALE_MIN) * sNorm;
      for (int c = 0; c < 2; c++) {
        for (int i = 0; i < OORT_IN_APS; i++) {
          oortInApLen[c][i] = static_cast<int>(clampLen(std::round(OORT_IN_AP_MS[c][i] * oInScale * ms), oortInAp[c][i].size()));
        }
      }
      const double modGuard = std::ceil(OORT_MOD_MAX_MS * ms) + 2;
      for (int i = 0; i < LINES; i++) {
        const double lenMs = OORT_LINE_MIN_MS[i] + (OORT_LINE_MAX_MS[i] - OORT_LINE_MIN_MS[i]) * sNorm;
        const double maxLen = static_cast<double>(oortLine[i].size()) - modGuard - 3;
        oortTarget[i] = static_cast<float>(clamp(lenMs * ms, modGuard + 1, maxLen));
      }
      const double oortAirHz = OORT_AIR_MIN_HZ + (OORT_AIR_MAX_HZ - OORT_AIR_MIN_HZ) * sNorm;
      oortAirCoef = 1.0 - std::exp((-2.0 * PI * oortAirHz) / sampleRate);
    }

    if (crossover != lastCrossover) {
      lastCrossover = crossover;
      const double fc = std::min(clamp(crossover, CROSSOVER_MIN_HZ, CROSSOVER_MAX_HZ), 0.45 * sampleRate);
      highCoef = svf::coefficients(std::tan((PI * fc) / sampleRate));
    }

    if (sizeChanged || lengthChanged) {
      lastLength = length;
      lastRoomPreDelay = rpd;

      // Room gains & Length-coupled pre-delay (0..roomPreDelay ms)
      const double roomPreMax = static_cast<double>(roomPreDel[0].size()) - 3.0;
      const float rPre = static_cast<float>(clamp(rpd * lNorm * (sampleRate / 1000.0), 0.0, roomPreMax));
      roomPreTarget[0] = roomPreTarget[1] = rPre;
      for (int c = 0; c < 2; c++) {
        for (int i = 0; i < TAPS; i++) {
          const double seconds = tapTarget[c][i] / sampleRate;
          tapGain[c][i] = static_cast<float>(tapBaseGain[c][i] * loss(seconds, l));
        }
      }
      double energy = 0;
      for (int i = 0; i < LINES; i++) {
        const double seconds = (static_cast<double>(lineTarget[i]) + roomLoopApLen[i]) / sampleRate;
        const double gMid = loss(seconds, l);
        const double gHi = loss(seconds, l * ROOM_HF_T60_RATIO);
        const double gLo = loss(seconds, l * ROOM_LF_T60_RATIO);
        lineGain[i] = static_cast<float>(gMid);
        roomShelfGain[i] = static_cast<float>(clamp(gHi / std::max(gMid, 1e-6), 0.55, 0.999));
        roomLowCut[i] = static_cast<float>(clamp(1.0 - gLo / std::max(gMid, 1e-6), 0.0, 0.25));
        energy += gMid * gMid;
      }
      tailNorm = std::sqrt(std::max(1.0 - energy / LINES, 1e-4));

      // Spring gains (0.15 s .. 8 s) and Length-coupled surf-drip dispersion intensity
      const double t60Spring = 0.15 * std::pow(8.0 / 0.15, lNorm);
      springInApG = SPRING_IN_AP_G_MIN + (SPRING_IN_AP_G_MAX - SPRING_IN_AP_G_MIN) * lNorm;
      springLoopApG = SPRING_LOOP_AP_G_MIN + (SPRING_LOOP_AP_G_MAX - SPRING_LOOP_AP_G_MIN) * lNorm;
      double spEnergy = 0;
      for (int i = 0; i < activeSprings; i++) {
        const double seconds = springTarget[i] / sampleRate;
        springGain[i] = static_cast<float>(loss(seconds, t60Spring));
        spEnergy += static_cast<double>(springGain[i]) * springGain[i];
      }
      for (int i = activeSprings; i < SPRING_MAX_LINES; i++) {
        springGain[i] = static_cast<float>(loss(springTarget[i] / sampleRate, t60Spring));
      }
      springNorm = std::sqrt(std::max(1.0 - spEnergy / activeSprings, 1e-3));

      // Plate decay (0.2 s .. 12 s) and Length-coupled pre-delay (0 .. 10 ms)
      const double t60Plate = 0.2 * std::pow(12.0 / 0.2, lNorm);
      const double roundTrip = (plateAp1Base[0] + plateDel1Target[0] + plateAp2Len[0] + plateDel2Target[0] +
                                plateAp1Base[1] + plateDel1Target[1] + plateAp2Len[1] + plateDel2Target[1]) / sampleRate;
      plateDecay = std::sqrt(clamp(loss(roundTrip, t60Plate), 0.01, 0.996));
      plateNorm = std::sqrt(std::max(1.0 - plateDecay * plateDecay, 0.02));
      const double preMax = static_cast<double>(platePreDel[0].size()) - 3.0;
      const float preTarget = static_cast<float>(clamp(PLATE_PRE_MAX_MS * lNorm * (sampleRate / 1000.0), 0.0, preMax));
      platePreTarget[0] = platePreTarget[1] = preTarget;

      // Oort decay: 3 s at min Length -> 60 s at 70% -> sub-infinite (~200 s) at 100%
      double oortMeanG2 = 0;
      const double t60Oort = lNorm <= 0.70
                                 ? 3.0 * std::pow(60.0 / 3.0, lNorm / 0.70)
                                 : 60.0 * std::pow(200.0 / 60.0, (lNorm - 0.70) / 0.30);
      for (int i = 0; i < LINES; i++) {
        const double seconds = (static_cast<double>(oortTarget[i]) + oortLoopApLen[i]) / sampleRate;
        const double g = clamp(loss(seconds, t60Oort), 0.01, 0.9985);
        oortGain[i] = static_cast<float>(g);
        oortMeanG2 += g * g;
      }
      oortNorm = std::sqrt(std::max(1.0 - oortMeanG2 / LINES, 0.04));
    }

    if (sizeChanged || lengthChanged || oortModChanged) {
      lastOortMod = om;
      // Subtle pitch-preserving drift scaled primarily with Length, slightly with Size, and mastered by Modulation.
      const double modMs = OORT_MOD_MAX_MS * om * (0.25 + 0.75 * lNorm) * (0.85 + 0.15 * sNorm);
      oortModSamples = (modMs * sampleRate) / 1000.0;
    }

    if (fresh) {
      fresh = false;
      std::copy(std::begin(roomPreTarget), std::end(roomPreTarget), std::begin(roomPreLen));
      for (int c = 0; c < 2; c++) std::copy(std::begin(tapTarget[c]), std::end(tapTarget[c]), std::begin(tapLen[c]));
      std::copy(std::begin(lineTarget), std::end(lineTarget), std::begin(lineLen));
      std::copy(std::begin(springTarget), std::end(springTarget), std::begin(springLen));
      std::copy(std::begin(platePreTarget), std::end(platePreTarget), std::begin(platePreLen));
      std::copy(std::begin(plateDel1Target), std::end(plateDel1Target), std::begin(plateDel1Len));
      std::copy(std::begin(plateDel2Target), std::end(plateDel2Target), std::begin(plateDel2Len));
      std::copy(std::begin(oortTarget), std::end(oortTarget), std::begin(oortLen));
    }
  }

  /** In-place, stereo. `mix` is 0 (dry) to 1 (wet). */
  void process(float* left, float* right, int offset, int n, double mix) DSP_NONBLOCKING {
    if (erLine[0].empty()) return;
    if (activeType == Spring) processSpring(left, right, offset, n, mix);
    else if (activeType == Plate) processPlate(left, right, offset, n, mix);
    else if (activeType == Oort) processOort(left, right, offset, n, mix);
    else processRoom(left, right, offset, n, mix);
  }

  /** The first geometric reflection's delay after the direct sound (excluding pre-delay), in seconds, for a room of `size` meters. */
  double firstReflectionSeconds(double size) const noexcept {
    const double s = clamp(size, SIZE_MIN_M, SIZE_MAX_M);
    const double sNorm = std::log(s / SIZE_MIN_M) / std::log(SIZE_MAX_M / SIZE_MIN_M);
    const double posBlend = roomPlacementBlend(sNorm);
    double first = 1e9;
    for (int c = 0; c < 2; c++) {
      for (int i = 0; i < TAPS; i++) {
        const double spm = roomTaps[0][c][i].secondsPerMeter + (roomTaps[1][c][i].secondsPerMeter - roomTaps[0][c][i].secondsPerMeter) * posBlend;
        first = std::min(first, spm);
      }
    }
    return first * s;
  }

 private:
  static constexpr double ER_GAIN = 0.24;
  static constexpr double ROOM_TAIL_DIRECT = 0.58;
  static constexpr double ROOM_TAIL_ER_INJ = 0.22;
  static constexpr double TAIL_GAIN = 1.15;
  static constexpr double WET_GAIN = 0.60;
  static constexpr double TAIL_MIN_S = 0.005;
  static constexpr double LINE_RATIO[LINES] = {1.000, 1.131, 1.263, 1.412, 1.567, 1.733, 1.911, 2.097};
  static constexpr double SIGN_LEFT[LINES] = {1, -1, 1, -1, 1, -1, 1, -1};
  static constexpr double SIGN_RIGHT[LINES] = {1, 1, -1, -1, 1, 1, -1, -1};
  static constexpr double SLEW = 0.25;
  // Room chamber/hall ER diffusers, Option-C in-loop diffusers, sub-threshold micro-modulation, stone-cathedral damping
  static constexpr int ROOM_ER_APS = 2;
  static constexpr double ROOM_ER_AP_MS[2][ROOM_ER_APS] = {{1.7, 3.1}, {1.9, 3.4}};
  static constexpr double ROOM_ER_AP_G = 0.42;
  static constexpr double ROOM_LOOP_AP_MS[LINES] = {4.7, 5.9, 7.1, 8.3, 9.7, 10.9, 12.1, 13.7};
  static constexpr double ROOM_LOOP_AP_G = 0.38;
  static constexpr double ROOM_MOD_MAX_MS = 0.22;
  static constexpr double ROOM_LFO_HZ[LINES] = {0.13, 0.19, 0.23, 0.31, 0.13, 0.19, 0.23, 0.31};
  static constexpr double ROOM_LFO_INIT_PHASE[LINES] = {0.0, 0.785398, 1.570796, 2.356194, PI, PI + 0.785398, PI + 1.570796, PI + 2.356194};
  static constexpr double ROOM_DAMP_HZ = 9000.0;
  static constexpr double ROOM_HF_T60_RATIO = 0.72;  // bright stone cathedral: highs decay at ~72% of midband T60 across all Sizes
  static constexpr double ROOM_LOW_SHELF_HZ = 140.0;
  static constexpr double ROOM_LF_T60_RATIO = 0.88;  // clean low-mids: ~88% of midband T60 so tail never warms up
  static constexpr double ROOM_WIDTH_MIN = 0.55;

  // Spring constants
  static constexpr int SPRING_IN_APS = 12;
  static constexpr int SPRING_LOOP_APS = 4;
  static constexpr int SPRING_MAX_LINES = 4;
  static constexpr double SPRING_IN_AP_G_MIN = 0.52;
  static constexpr double SPRING_IN_AP_G_MAX = 0.74;
  static constexpr double SPRING_LOOP_AP_G_MIN = 0.35;
  static constexpr double SPRING_LOOP_AP_G_MAX = 0.58;
  static constexpr double SPRING_DAMP_MIN_HZ = 4000.0;
  static constexpr double SPRING_DAMP_MAX_HZ = 6000.0;
  static constexpr double SPRING_COUP_MAX = 0.05;
  static constexpr double SPRING_SAG_MIN_MS = 0.15;
  static constexpr double SPRING_SAG_MAX_MS = 1.25;
  static constexpr double SPRING_MAX_MS_CEIL = 80.0;
  static constexpr double SPRING_IN_AP_MS[SPRING_IN_APS] = {
      0.21, 0.23, 0.25, 0.27, 0.29, 0.31, 0.33, 0.36, 0.39, 0.42, 0.45, 0.48};
  static constexpr double SPRING_LOOP_AP_MS[SPRING_LOOP_APS] = {0.22, 0.28, 0.35, 0.43};
  // Pair 1 (L1, R1) active for 2 springs; Pair 2 (L2, R2) added for 4 springs.
  static constexpr double SPRING_MIN_MS[SPRING_MAX_LINES] = {30.0, 35.0, 38.0, 43.0};
  static constexpr double SPRING_MAX_MS[SPRING_MAX_LINES] = {70.0, 80.0, 61.0, 74.0};
  static constexpr double SPRING_WET_GAIN = 0.62;

  // Plate constants (silky true-stereo Dattorro figure-8)
  static constexpr int PLATE_IN_APS = 4;
  static constexpr double PLATE_PRE_MAX_MS = 10.0;
  static constexpr double PLATE_IN_LP_HZ = 6000.0;
  static constexpr double PLATE_DRIVE_MIN = 1.15;
  static constexpr double PLATE_DRIVE_MAX = 2.2;
  static constexpr double PLATE_TUBE_BIAS = 0.08;
  static constexpr double PLATE_IN_SCALE_MIN = 0.90;
  static constexpr double PLATE_IN_SCALE_MAX = 1.10;
  static constexpr double PLATE_SCALE_MIN = 0.55;
  static constexpr double PLATE_SCALE_MAX = 1.5;
  static constexpr double PLATE_MOD_MS = 0.4;
  static constexpr double PLATE_DAMP_MIN_HZ = 5000.0;
  static constexpr double PLATE_DAMP_MAX_HZ = 10000.0;
  static constexpr double PLATE_SHELF_GAIN = 0.7079457843841379;  // -3 dB airy high-shelf per pass above corner
  static constexpr double PLATE_IN_AP_MS[2][PLATE_IN_APS] = {
      {4.77, 3.59, 12.73, 9.31},
      {5.11, 3.83, 13.19, 9.77},
  };
  static constexpr double PLATE_IN_AP_G[PLATE_IN_APS] = {0.75, 0.75, 0.65, 0.65};
  static constexpr double PLATE_AP1_MS[2] = {14.7, 19.8};
  static constexpr double PLATE_DEL1_MS[2] = {97.2, 92.1};
  static constexpr double PLATE_AP2_MS[2] = {39.3, 58.0};
  static constexpr double PLATE_DEL2_MS[2] = {81.3, 69.1};
  static constexpr double PLATE_WET_GAIN = 0.52;

  // Oort constants (true-stereo 60 ms pre-delay, 60..300 ms bloom, 150..500 ms FDN + vapor APs, pitch-preserving drift)
  static constexpr int OORT_IN_APS = 6;
  static constexpr double OORT_PRE_DELAY_MS = 60.0;
  static constexpr double OORT_IN_SCALE_MIN = 1.0;
  static constexpr double OORT_IN_SCALE_MAX = 5.0;
  static constexpr double OORT_BLOOM_G_MIN = 0.35;
  static constexpr double OORT_BLOOM_G_MAX = 0.72;
  static constexpr double OORT_LOOP_AP_G = 0.55;
  static constexpr double OORT_MOD_MAX_MS = 0.85;
  static constexpr double OORT_AIR_MIN_HZ = 6000.0;
  static constexpr double OORT_AIR_MAX_HZ = 10000.0;
  static constexpr double OORT_LOW_SHELF_HZ = 100.0;
  static constexpr double OORT_LOW_SHELF_CUT = 0.09;  // gentle static ~-0.8 dB/pass below 100 Hz
  static constexpr double OORT_TARGET_ENERGY = 0.45;
  static constexpr double OORT_CEILING = 3.0;
  static constexpr double OORT_BLOOM_TAP = 0.20;
  static constexpr double OORT_WET_GAIN = 0.65;
  // Asymmetric L/R base diffuser lengths summing to 60 ms at min Size -> 300 ms at max Size.
  static constexpr double OORT_IN_AP_MS[2][OORT_IN_APS] = {
      {4.1, 6.3, 8.7, 11.3, 13.7, 15.9},
      {4.4, 6.1, 9.1, 10.9, 13.3, 16.2},
  };
  static constexpr double OORT_LINE_MIN_MS[LINES] = {150.3, 163.7, 179.1, 194.9, 211.3, 229.7, 247.9, 267.1};
  static constexpr double OORT_LINE_MAX_MS[LINES] = {281.3, 307.9, 335.7, 365.3, 397.1, 429.7, 463.9, 499.7};
  static constexpr double OORT_LOOP_AP_MS[LINES] = {11.3, 13.1, 15.7, 17.9, 20.3, 22.9, 25.7, 28.9};
  // 4 mirrored opposite-phase pairs (0/4, 1/5, 2/6, 3/7) for symmetrical pitch-preserving drift.
  static constexpr double OORT_LFO_HZ[LINES] = {0.071, 0.113, 0.157, 0.211, 0.071, 0.113, 0.157, 0.211};
  static constexpr double OORT_LFO_INIT_PHASE[LINES] = {0.0, 0.785398, 1.570796, 2.356194, PI, PI + 0.785398, PI + 1.570796, PI + 2.356194};

  struct Tap {
    double secondsPerMeter = 0;
    double gain = 0;
    double left = 0;
    double right = 0;
  };

  double sampleRate = 48000;
  Tap roomTaps[2][2][TAPS];  // [0=close, 1=mid][0=L source, 1=R source][tap]

  // Room state
  svf::Stage roomHighPass[2][2];
  std::vector<float> roomPreDel[2];
  std::int32_t roomPreW[2] = {};
  float roomPreLen[2] = {}, roomPreTarget[2] = {}, roomPreStep[2] = {};
  std::vector<float> erLine[2];
  std::int32_t erW[2] = {};
  float tapLen[2][TAPS] = {};
  float tapTarget[2][TAPS] = {};
  float tapStep[2][TAPS] = {};
  float tapBaseGain[2][TAPS] = {};
  float tapGain[2][TAPS] = {};
  float tapPanL[2][TAPS] = {};
  float tapPanR[2][TAPS] = {};
  std::vector<float> roomErAp[2][ROOM_ER_APS];
  std::int32_t roomErApW[2][ROOM_ER_APS] = {};
  int roomErApLen[2][ROOM_ER_APS] = {};

  std::vector<float> tail[LINES];
  std::int32_t tailW[LINES] = {};
  float lineLen[LINES] = {};
  float lineTarget[LINES] = {};
  float lineStep[LINES] = {};
  float lineGain[LINES] = {};
  float roomShelfGain[LINES] = {};
  float roomLowCut[LINES] = {};
  std::vector<float> roomLoopAp[LINES];
  std::int32_t roomLoopApW[LINES] = {};
  int roomLoopApLen[LINES] = {};
  float roomDamp[LINES] = {};
  float roomLow[LINES] = {};
  float roomDcX[LINES] = {};
  float roomDcY[LINES] = {};
  double roomLfoPhase[LINES] = {0.0, 0.785398, 1.570796, 2.356194, PI, PI + 0.785398, PI + 1.570796, PI + 2.356194};
  double roomLfoInc[LINES] = {};
  double roomDampCoef = 0.5;
  double roomLowCoef = 0.01;
  double roomTailWidth = 0.85;
  double tailNorm = 1;

  // Spring state
  std::vector<float> springInAp[SPRING_IN_APS];
  std::int32_t springInApW[SPRING_IN_APS] = {};
  int springInApLen[SPRING_IN_APS] = {};
  std::vector<float> springLoopAp[SPRING_MAX_LINES][SPRING_LOOP_APS];
  std::int32_t springLoopApW[SPRING_MAX_LINES][SPRING_LOOP_APS] = {};
  int springLoopApLen[SPRING_LOOP_APS] = {};
  std::vector<float> springLine[SPRING_MAX_LINES];
  std::int32_t springW[SPRING_MAX_LINES] = {};
  float springLen[SPRING_MAX_LINES] = {};
  float springTarget[SPRING_MAX_LINES] = {};
  float springStep[SPRING_MAX_LINES] = {};
  float springGain[SPRING_MAX_LINES] = {};
  float springLp[SPRING_MAX_LINES] = {};
  double springInApG = 0.6;
  double springLoopApG = 0.45;
  double springLpCoef = 0.5;
  double springCoupSin = 0.0;
  double springCoupCos = 1.0;
  double springSagMaxSamples = 0.0;
  double springSagAtk = 0.01;
  double springSagRel = 0.001;
  double springEnv = 0.0;
  double springNorm = 1;

  // Plate state
  svf::Stage plateHighPass[2][2];
  std::vector<float> platePreDel[2];
  std::int32_t platePreW[2] = {};
  float platePreLen[2] = {}, platePreTarget[2] = {}, platePreStep[2] = {};
  float plateInLp[2] = {};
  double plateInLpCoef = 0.5;
  double plateDrive = PLATE_DRIVE_MIN;
  std::vector<float> plateInAp[2][PLATE_IN_APS];
  std::int32_t plateInApW[2][PLATE_IN_APS] = {};
  int plateInApLen[2][PLATE_IN_APS] = {};
  std::vector<float> plateAp1[2], plateDel1[2], plateAp2[2], plateDel2[2];
  std::int32_t plateAp1W[2] = {}, plateDel1W[2] = {}, plateAp2W[2] = {}, plateDel2W[2] = {};
  float plateAp1Base[2] = {};
  float plateDel1Len[2] = {}, plateDel1Target[2] = {}, plateDel1Step[2] = {};
  int plateAp2Len[2] = {};
  float plateDel2Len[2] = {}, plateDel2Target[2] = {}, plateDel2Step[2] = {};
  float plateDamp[2] = {};
  float plateCross[2] = {};
  double plateDampCoef = 0.5;
  double plateDecay = 0.5;
  double plateNorm = 1;
  double plateLfoPhase[2] = {0.0, PI * 0.5};
  double plateLfoInc[2] = {0.0, 0.0};

  // Oort state
  svf::Stage oortHighPass[2][2];
  std::vector<float> oortPreDel[2];
  std::int32_t oortPreW[2] = {};
  int oortPreLen = 1;
  std::vector<float> oortInAp[2][OORT_IN_APS];
  std::int32_t oortInApW[2][OORT_IN_APS] = {};
  int oortInApLen[2][OORT_IN_APS] = {};
  std::vector<float> oortLoopAp[LINES];
  std::int32_t oortLoopApW[LINES] = {};
  int oortLoopApLen[LINES] = {};
  std::vector<float> oortLine[LINES];
  std::int32_t oortW[LINES] = {};
  float oortLen[LINES] = {};
  float oortTarget[LINES] = {};
  float oortStep[LINES] = {};
  float oortGain[LINES] = {};
  float oortAir[LINES] = {};
  float oortLow[LINES] = {};
  float oortDcX[LINES] = {};
  float oortDcY[LINES] = {};
  double oortBloomG = 0.62;
  double oortModSamples = 0.0;
  double oortAirCoef = 0.5;
  double oortLowCoef = 0.01;
  double oortEnvCoef = 0.0005;
  double oortNorm = 1;
  double oortLfoPhase[LINES] = {0.0, 0.785398, 1.570796, 2.356194, PI, PI + 0.785398, PI + 1.570796, PI + 2.356194};
  double oortLfoInc[LINES] = {};
  double oortEnergy = 0;

  // Shared crossover + mode fade
  svf::Stage highPass[2];
  svf::Coefficients highCoef;
  double fade = 1.0;
  double fadeStep = 0.001;

  double lastSize = -1;
  double lastLength = -1;
  double lastCrossover = -1;
  int lastType = -1;
  int lastSprings = -1;
  int lastPlateTaps = -1;
  double lastOortMod = -1;
  double lastOortBloom = -1;
  double lastRoomPreDelay = -1;
  int activeType = Room;
  int activeSprings = 2;
  int activePlateTaps = 7;
  bool fresh = true;

  void resetRoom() noexcept {
    for (int c = 0; c < 2; c++) {
      for (auto& s : roomHighPass[c]) s.reset();
      std::fill(roomPreDel[c].begin(), roomPreDel[c].end(), 0.0f);
      roomPreW[c] = 0;
      roomPreLen[c] = roomPreTarget[c];
      std::fill(erLine[c].begin(), erLine[c].end(), 0.0f);
      erW[c] = 0;
      std::copy(std::begin(tapTarget[c]), std::end(tapTarget[c]), std::begin(tapLen[c]));
      for (int i = 0; i < ROOM_ER_APS; i++) {
        std::fill(roomErAp[c][i].begin(), roomErAp[c][i].end(), 0.0f);
        roomErApW[c][i] = 0;
      }
    }
    for (int i = 0; i < LINES; i++) {
      std::fill(tail[i].begin(), tail[i].end(), 0.0f);
      tailW[i] = 0;
      std::fill(roomLoopAp[i].begin(), roomLoopAp[i].end(), 0.0f);
      roomLoopApW[i] = 0;
      roomDamp[i] = 0.0f;
      roomLow[i] = 0.0f;
      roomDcX[i] = 0.0f;
      roomDcY[i] = 0.0f;
      roomLfoPhase[i] = ROOM_LFO_INIT_PHASE[i];
    }
    std::copy(std::begin(lineTarget), std::end(lineTarget), std::begin(lineLen));
  }

  void clearSpringPair(int pair) noexcept {
    for (int k = 0; k < 2; k++) {
      const int idx = pair * 2 + k;
      std::fill(springLine[idx].begin(), springLine[idx].end(), 0.0f);
      springW[idx] = 0;
      springLp[idx] = 0.0f;
      springLen[idx] = springTarget[idx];
      for (int a = 0; a < SPRING_LOOP_APS; a++) {
        std::fill(springLoopAp[idx][a].begin(), springLoopAp[idx][a].end(), 0.0f);
        springLoopApW[idx][a] = 0;
      }
    }
  }

  void resetSpring() noexcept {
    for (auto& line : springInAp) std::fill(line.begin(), line.end(), 0.0f);
    std::fill(std::begin(springInApW), std::end(springInApW), 0);
    clearSpringPair(0);
    clearSpringPair(1);
    springEnv = 0.0;
  }

  void resetPlate() noexcept {
    for (int c = 0; c < 2; c++) {
      for (auto& s : plateHighPass[c]) s.reset();
      std::fill(platePreDel[c].begin(), platePreDel[c].end(), 0.0f);
      platePreW[c] = 0;
      platePreLen[c] = platePreTarget[c];
      plateInLp[c] = 0.0f;
      for (int i = 0; i < PLATE_IN_APS; i++) {
        std::fill(plateInAp[c][i].begin(), plateInAp[c][i].end(), 0.0f);
        plateInApW[c][i] = 0;
      }
    }
    for (int h = 0; h < 2; h++) {
      std::fill(plateAp1[h].begin(), plateAp1[h].end(), 0.0f);
      std::fill(plateDel1[h].begin(), plateDel1[h].end(), 0.0f);
      std::fill(plateAp2[h].begin(), plateAp2[h].end(), 0.0f);
      std::fill(plateDel2[h].begin(), plateDel2[h].end(), 0.0f);
      plateAp1W[h] = plateDel1W[h] = plateAp2W[h] = plateDel2W[h] = 0;
      plateDamp[h] = 0.0f;
      plateCross[h] = 0.0f;
      plateDel1Len[h] = plateDel1Target[h];
      plateDel2Len[h] = plateDel2Target[h];
    }
  }

  void resetOort() noexcept {
    for (int c = 0; c < 2; c++) {
      for (auto& s : oortHighPass[c]) s.reset();
      std::fill(oortPreDel[c].begin(), oortPreDel[c].end(), 0.0f);
      oortPreW[c] = 0;
      for (int i = 0; i < OORT_IN_APS; i++) {
        std::fill(oortInAp[c][i].begin(), oortInAp[c][i].end(), 0.0f);
        oortInApW[c][i] = 0;
      }
    }
    for (int i = 0; i < LINES; i++) {
      std::fill(oortLoopAp[i].begin(), oortLoopAp[i].end(), 0.0f);
      oortLoopApW[i] = 0;
      std::fill(oortLine[i].begin(), oortLine[i].end(), 0.0f);
      oortW[i] = 0;
      oortAir[i] = 0.0f;
      oortLow[i] = 0.0f;
      oortDcX[i] = 0.0f;
      oortDcY[i] = 0.0f;
      oortLfoPhase[i] = OORT_LFO_INIT_PHASE[i];
    }
    std::copy(std::begin(oortTarget), std::end(oortTarget), std::begin(oortLen));
    oortEnergy = 0;
  }

  inline double stepFade() noexcept {
    if (fade >= 1.0) return 1.0;
    fade = std::min(1.0, fade + fadeStep);
    return fade;
  }

  void processRoom(float* left, float* right, int offset, int n, double mix) DSP_NONBLOCKING {
    const WetDryGains xfade = wetDryGains(mix);
    const double wetBase = xfade.wet * WET_GAIN;
    const double dry = xfade.dry;
    const double outScale = (tailNorm * TAIL_GAIN) / std::sqrt(static_cast<double>(LINES) * 0.5);
    const double dampA = roomDampCoef;
    const double lowA = roomLowCoef;
    const double width = roomTailWidth;
    const double modSamples = (ROOM_MOD_MAX_MS * sampleRate) / 1000.0;
    const int preSz = static_cast<int>(roomPreDel[0].size());
    const int erSize = static_cast<int>(erLine[0].size());

    glide(roomPreLen, roomPreTarget, roomPreStep, 2, n);
    for (int c = 0; c < 2; c++) glide(tapLen[c], tapTarget[c], tapStep[c], TAPS, n);
    glide(lineLen, lineTarget, lineStep, LINES, n);

    for (int s = 0; s < n; s++) {
      const double xl = left[offset + s];
      const double xr = right[offset + s];
      const double rawIn[2] = {xl, xr};
      double pre[2];

      // True-stereo Crossover -> Length-coupled stereo pre-delay (0..roomPreDelay ms).
      for (int c = 0; c < 2; c++) {
        const double hp = roomHighPass[c][1].high(roomHighPass[c][0].high(rawIn[c], highCoef), highCoef);
        const double pLen = static_cast<double>(roomPreLen[c]) + roomPreStep[c];
        roomPreLen[c] = static_cast<float>(pLen);
        roomPreDel[c][roomPreW[c]] = static_cast<float>(hp);
        pre[c] = pLen <= 1e-4 ? hp : read(roomPreDel[c].data(), preSz, roomPreW[c], pLen);
        roomPreW[c] = roomPreW[c] + 1 >= preSz ? 0 : roomPreW[c] + 1;
        erLine[c][erW[c]] = static_cast<float>(pre[c]);
      }

      // 24 true-stereo image-source early reflections per source with natural cross-feed.
      double erSum[2] = {0.0, 0.0};
      for (int c = 0; c < 2; c++) {
        for (int i = 0; i < TAPS; i++) {
          const double len = static_cast<double>(tapLen[c][i]) + tapStep[c][i];
          tapLen[c][i] = static_cast<float>(len);
          const double r = read(erLine[c].data(), erSize, erW[c], len) * tapGain[c][i];
          erSum[0] += r * tapPanL[c][i];
          erSum[1] += r * tapPanR[c][i];
        }
        erW[c] = erW[c] + 1 >= erSize ? 0 : erW[c] + 1;
      }

      // Light chamber/hall ER blending even at small Size (preserves large-size discrete slap).
      double erOut[2];
      for (int c = 0; c < 2; c++) {
        double x = erSum[c] * ER_GAIN;
        for (int i = 0; i < ROOM_ER_APS; i++) {
          const int sz = static_cast<int>(roomErAp[c][i].size());
          int r = roomErApW[c][i] - roomErApLen[c][i];
          if (r < 0) r += sz;
          const double d = roomErAp[c][i][r];
          const double v = x - ROOM_ER_AP_G * d;
          roomErAp[c][i][roomErApW[c][i]] = static_cast<float>(v);
          roomErApW[c][i] = roomErApW[c][i] + 1 >= sz ? 0 : roomErApW[c][i] + 1;
          x = d + ROOM_ER_AP_G * v;
        }
        erOut[c] = x;
      }

      // Parallel/hybrid true-stereo injection into the 8-line FDN (no input diffusion: Option C).
      const double injectL = pre[0] * ROOM_TAIL_DIRECT + erOut[0] * ROOM_TAIL_ER_INJ;
      const double injectR = pre[1] * ROOM_TAIL_DIRECT + erOut[1] * ROOM_TAIL_ER_INJ;

      double z[LINES];
      double sum = 0.0, rawL = 0.0, rawR = 0.0;
      for (int i = 0; i < LINES; i++) {
        const int sz = static_cast<int>(tail[i].size());
        const double baseLen = static_cast<double>(lineLen[i]) + lineStep[i];
        lineLen[i] = static_cast<float>(baseLen);
        roomLfoPhase[i] += roomLfoInc[i];
        if (roomLfoPhase[i] >= 2.0 * PI) roomLfoPhase[i] -= 2.0 * PI;
        const double modLen = clamp(baseLen + std::sin(roomLfoPhase[i]) * modSamples, 2.5, sz - 3.0);
        double sig = readCubic(tail[i].data(), sz, tailW[i], modLen);

        // Option C: in-loop diffusion only — sharp slap upfront, progressively denser tail.
        const int apSz = static_cast<int>(roomLoopAp[i].size());
        int apR = roomLoopApW[i] - roomLoopApLen[i];
        if (apR < 0) apR += apSz;
        const double apD = roomLoopAp[i][apR];
        const double apV = sig - ROOM_LOOP_AP_G * apD;
        roomLoopAp[i][roomLoopApW[i]] = static_cast<float>(apV);
        roomLoopApW[i] = roomLoopApW[i] + 1 >= apSz ? 0 : roomLoopApW[i] + 1;
        sig = apD + ROOM_LOOP_AP_G * apV;

        // Stone-cathedral damping: T60-calibrated bright ~9 kHz high-shelf + clean ~140 Hz low-shelf + DC blocker.
        roomDamp[i] = static_cast<float>(roomDamp[i] + dampA * (sig - roomDamp[i]));
        const double hf = roomDamp[i] + static_cast<double>(roomShelfGain[i]) * (sig - roomDamp[i]);
        roomLow[i] = static_cast<float>(roomLow[i] + lowA * (hf - roomLow[i]));
        const double shelved = hf - static_cast<double>(roomLowCut[i]) * roomLow[i];
        const double dc = shelved - roomDcX[i] + 0.9995 * roomDcY[i];
        roomDcX[i] = static_cast<float>(shelved);
        roomDcY[i] = static_cast<float>(dc);

        z[i] = dc * lineGain[i];
        sum += z[i];
        if (i < 4) rawL += dc * SIGN_LEFT[i];
        else rawR += dc * SIGN_LEFT[i];
      }
      const double h = (2.0 / LINES) * sum;
      for (int i = 0; i < LINES; i++) {
        const int sz = static_cast<int>(tail[i].size());
        const double inj = (i < 4 ? injectL : injectR) * SIGN_LEFT[i];
        tail[i][tailW[i]] = static_cast<float>(z[i] - h + inj);
        tailW[i] = tailW[i] + 1 >= sz ? 0 : tailW[i] + 1;
      }

      // Size-coupled late-tail stereo width: focused when close-mic'd, full wide cathedral at large Size.
      const double mid = 0.5 * (rawL + rawR);
      const double side = 0.5 * (rawL - rawR) * width;
      const double tailL = (mid + side) * outScale;
      const double tailR = (mid - side) * outScale;

      const double wet = wetBase * stepFade();
      left[offset + s] = static_cast<float>(xl * dry + (erOut[0] + tailL) * wet);
      right[offset + s] = static_cast<float>(xr * dry + (erOut[1] + tailR) * wet);
    }

    settle(roomPreLen, roomPreTarget, roomPreStep, 2);
    for (int c = 0; c < 2; c++) settle(tapLen[c], tapTarget[c], tapStep[c], TAPS);
    settle(lineLen, lineTarget, lineStep, LINES);
  }

  void processSpring(float* left, float* right, int offset, int n, double mix) DSP_NONBLOCKING {
    const WetDryGains xfade = wetDryGains(mix);
    const double wetBase = xfade.wet * SPRING_WET_GAIN;
    const double dry = xfade.dry;
    const double lpA = springLpCoef;
    const double inG = springInApG;
    const double loopG = springLoopApG;
    const double cCos = springCoupCos;
    const double cSin = springCoupSin;
    const int pairs = activeSprings / 2;
    const double countNorm = pairs == 2 ? 0.7071067811865475 : 1.0;
    const double outScale = springNorm * countNorm * 1.15;

    glide(springLen, springTarget, springStep, SPRING_MAX_LINES, n);

    for (int s = 0; s < n; s++) {
      const double xl = left[offset + s];
      const double xr = right[offset + s];
      const double hp = highPass[1].high(highPass[0].high(0.5 * (xl + xr), highCoef), highCoef);

      // Transient envelope follower for hit-driven pitch sag (static springs when steady/soft).
      const double mag = std::fabs(hp);
      springEnv += (mag > springEnv ? springSagAtk : springSagRel) * (mag - springEnv);
      const double sagSamples = std::min(springEnv, 1.5) * springSagMaxSamples;

      // Clean input pushed just into a touch of warm transducer saturation.
      double x = std::tanh(hp * 1.15) / 1.15;

      // High surf-drip input dispersion (~4.5 kHz), intensity scaled with Length.
      for (int i = 0; i < SPRING_IN_APS; i++) {
        const int sz = static_cast<int>(springInAp[i].size());
        int r = springInApW[i] - springInApLen[i];
        if (r < 0) r += sz;
        const double d = springInAp[i][r];
        const double v = x - inG * d;
        springInAp[i][springInApW[i]] = static_cast<float>(v);
        springInApW[i] = springInApW[i] + 1 >= sz ? 0 : springInApW[i] + 1;
        x = d + inG * v;
      }

      double sumL = 0.0, sumR = 0.0;
      for (int p = 0; p < pairs; p++) {
        const int idxL = p * 2;

        double y[2];
        for (int k = 0; k < 2; k++) {
          const int idx = idxL + k;
          const int sz = static_cast<int>(springLine[idx].size());
          const double baseLen = static_cast<double>(springLen[idx]) + springStep[idx];
          springLen[idx] = static_cast<float>(baseLen);
          const double readLen = clamp(baseLen + sagSamples, 1.0, static_cast<double>(sz - 3));
          double sig = read(springLine[idx].data(), sz, springW[idx], readLen);

          // In-loop surf-drip re-dispersion so every bounce gets progressively more liquid.
          for (int a = 0; a < SPRING_LOOP_APS; a++) {
            const int apSz = static_cast<int>(springLoopAp[idx][a].size());
            int apR = springLoopApW[idx][a] - springLoopApLen[a];
            if (apR < 0) apR += apSz;
            const double d = springLoopAp[idx][a][apR];
            const double v = sig - loopG * d;
            springLoopAp[idx][a][springLoopApW[idx][a]] = static_cast<float>(v);
            springLoopApW[idx][a] = springLoopApW[idx][a] + 1 >= apSz ? 0 : springLoopApW[idx][a] + 1;
            sig = d + loopG * v;
          }

          // Sliding 4..6 kHz loop damping.
          springLp[idx] = static_cast<float>(springLp[idx] + lpA * (sig - springLp[idx]));
          y[k] = springLp[idx];
        }

        // Energy-preserving 0..5% cross-coupling between L and R springs; clean linear decay.
        const double fbL = cCos * y[0] + cSin * y[1];
        const double fbR = -cSin * y[0] + cCos * y[1];
        const double fb[2] = {fbL, fbR};
        for (int k = 0; k < 2; k++) {
          const int idx = idxL + k;
          const int sz = static_cast<int>(springLine[idx].size());
          springLine[idx][springW[idx]] = static_cast<float>(x * 0.55 + fb[k] * springGain[idx]);
          springW[idx] = springW[idx] + 1 >= sz ? 0 : springW[idx] + 1;
        }

        sumL += y[0];
        sumR += y[1];
      }

      // 70% Left / 70% Right stereo pan (85/15 split per side).
      const double wetL = (0.85 * sumL + 0.15 * sumR) * outScale;
      const double wetR = (0.15 * sumL + 0.85 * sumR) * outScale;
      const double wet = wetBase * stepFade();
      left[offset + s] = static_cast<float>(xl * dry + wetL * wet);
      right[offset + s] = static_cast<float>(xr * dry + wetR * wet);
    }

    settle(springLen, springTarget, springStep, SPRING_MAX_LINES);
  }

  void processPlate(float* left, float* right, int offset, int n, double mix) DSP_NONBLOCKING {
    const WetDryGains xfade = wetDryGains(mix);
    const double wetBase = xfade.wet * PLATE_WET_GAIN;
    const double dry = xfade.dry;
    const double inLpA = plateInLpCoef;
    const double dampA = plateDampCoef;
    const double g = plateDecay;
    const double drive = plateDrive;
    const double biasTanh = std::tanh(PLATE_TUBE_BIAS);
    const double tubeNorm = 1.0 / (drive * (1.0 - biasTanh * biasTanh));
    const double modSamples = (PLATE_MOD_MS * sampleRate) / 1000.0;
    const bool sevenTaps = activePlateTaps == 7;
    const double outScale = plateNorm * (sevenTaps ? 0.61 : 0.72);
    const int preSz = static_cast<int>(platePreDel[0].size());

    glide(platePreLen, platePreTarget, platePreStep, 2, n);
    glide(plateDel1Len, plateDel1Target, plateDel1Step, 2, n);
    glide(plateDel2Len, plateDel2Target, plateDel2Step, 2, n);

    for (int s = 0; s < n; s++) {
      const double xl = left[offset + s];
      const double xr = right[offset + s];
      const double rawIn[2] = {xl, xr};
      double diffused[2];

      // True-stereo Crossover -> 0..10 ms pre-delay -> 6 kHz LPF -> Size-scaled tube soft-clipper -> 4-stage stereo input diffuser.
      for (int c = 0; c < 2; c++) {
        const double hp = plateHighPass[c][1].high(plateHighPass[c][0].high(rawIn[c], highCoef), highCoef);

        const double preLen = static_cast<double>(platePreLen[c]) + platePreStep[c];
        platePreLen[c] = static_cast<float>(preLen);
        platePreDel[c][platePreW[c]] = static_cast<float>(hp);
        const double preOut = preLen <= 1e-4 ? hp : read(platePreDel[c].data(), preSz, platePreW[c], preLen);
        platePreW[c] = platePreW[c] + 1 >= preSz ? 0 : platePreW[c] + 1;

        plateInLp[c] = static_cast<float>(plateInLp[c] + inLpA * (preOut - plateInLp[c]));
        double x = (std::tanh(drive * plateInLp[c] + PLATE_TUBE_BIAS) - biasTanh) * tubeNorm;

        for (int i = 0; i < PLATE_IN_APS; i++) {
          const int sz = static_cast<int>(plateInAp[c][i].size());
          int r = plateInApW[c][i] - plateInApLen[c][i];
          if (r < 0) r += sz;
          const double d = plateInAp[c][i][r];
          const double v = x - PLATE_IN_AP_G[i] * d;
          plateInAp[c][i][plateInApW[c][i]] = static_cast<float>(v);
          plateInApW[c][i] = plateInApW[c][i] + 1 >= sz ? 0 : plateInApW[c][i] + 1;
          x = d + PLATE_IN_AP_G[i] * v;
        }
        diffused[c] = x;
      }

      double tapL = 0, tapR = 0;
      double nextCross[2];
      for (int h = 0; h < 2; h++) {
        const double in = diffused[h] * 0.5 + g * plateCross[1 - h];

        // Subtle pitch-stable de-ringing on decay AP1 only
        plateLfoPhase[h] += plateLfoInc[h];
        if (plateLfoPhase[h] >= 2.0 * PI) plateLfoPhase[h] -= 2.0 * PI;
        const int ap1Sz = static_cast<int>(plateAp1[h].size());
        const double ap1Len = clamp(static_cast<double>(plateAp1Base[h]) + std::sin(plateLfoPhase[h]) * modSamples, 1.0, ap1Sz - 3.0);
        const double ap1D = read(plateAp1[h].data(), ap1Sz, plateAp1W[h], ap1Len);
        const double ap1V = in + 0.7 * ap1D;
        plateAp1[h][plateAp1W[h]] = static_cast<float>(ap1V);
        plateAp1W[h] = plateAp1W[h] + 1 >= ap1Sz ? 0 : plateAp1W[h] + 1;
        const double ap1Out = ap1D - 0.7 * ap1V;

        // Delay 1
        const int d1Sz = static_cast<int>(plateDel1[h].size());
        const double d1Len = static_cast<double>(plateDel1Len[h]) + plateDel1Step[h];
        plateDel1Len[h] = static_cast<float>(d1Len);
        plateDel1[h][plateDel1W[h]] = static_cast<float>(ap1Out);
        const double d1Out = read(plateDel1[h].data(), d1Sz, plateDel1W[h], d1Len);

        // Size-driven 5..10 kHz airy high-shelf damping
        plateDamp[h] = static_cast<float>(plateDamp[h] + dampA * (d1Out - plateDamp[h]));
        const double damped = plateDamp[h] + PLATE_SHELF_GAIN * (d1Out - plateDamp[h]);

        // Decay AP2
        const int ap2Sz = static_cast<int>(plateAp2[h].size());
        int ap2R = plateAp2W[h] - plateAp2Len[h];
        if (ap2R < 0) ap2R += ap2Sz;
        const double ap2D = plateAp2[h][ap2R];
        const double ap2V = damped - 0.5 * ap2D;
        plateAp2[h][plateAp2W[h]] = static_cast<float>(ap2V);
        const double ap2Out = ap2D + 0.5 * ap2V;

        // Delay 2
        const int d2Sz = static_cast<int>(plateDel2[h].size());
        const double d2Len = static_cast<double>(plateDel2Len[h]) + plateDel2Step[h];
        plateDel2Len[h] = static_cast<float>(d2Len);
        plateDel2[h][plateDel2W[h]] = static_cast<float>(ap2Out);
        const double d2Out = read(plateDel2[h].data(), d2Sz, plateDel2W[h], d2Len);

        nextCross[h] = d2Out;

        if (sevenTaps) {
          const double ap2LenD = static_cast<double>(plateAp2Len[h]);
          if (h == 0) {
            tapL += read(plateDel1[0].data(), d1Sz, plateDel1W[0], d1Len * 0.11) +
                    read(plateDel1[0].data(), d1Sz, plateDel1W[0], d1Len * 0.67) -
                    read(plateAp2[0].data(), ap2Sz, plateAp2W[0], ap2LenD * 0.48) +
                    read(plateDel2[0].data(), d2Sz, plateDel2W[0], d2Len * 0.53);
            tapR += -read(plateDel1[0].data(), d1Sz, plateDel1W[0], d1Len * 0.29) -
                    read(plateAp2[0].data(), ap2Sz, plateAp2W[0], ap2LenD * 0.73) +
                    read(plateDel2[0].data(), d2Sz, plateDel2W[0], d2Len * 0.81);
          } else {
            tapL += -read(plateDel1[1].data(), d1Sz, plateDel1W[1], d1Len * 0.23) -
                    read(plateAp2[1].data(), ap2Sz, plateAp2W[1], ap2LenD * 0.61) +
                    read(plateDel2[1].data(), d2Sz, plateDel2W[1], d2Len * 0.77);
            tapR += read(plateDel1[1].data(), d1Sz, plateDel1W[1], d1Len * 0.13) +
                    read(plateDel1[1].data(), d1Sz, plateDel1W[1], d1Len * 0.71) -
                    read(plateAp2[1].data(), ap2Sz, plateAp2W[1], ap2LenD * 0.41) +
                    read(plateDel2[1].data(), d2Sz, plateDel2W[1], d2Len * 0.47);
          }
        } else {
          const double d1Mid = read(plateDel1[h].data(), d1Sz, plateDel1W[h], d1Len * 0.37);
          const double d1Late = read(plateDel1[h].data(), d1Sz, plateDel1W[h], d1Len * 0.73);
          const double d2Tap = read(plateDel2[h].data(), d2Sz, plateDel2W[h], d2Len * 0.53);
          if (h == 0) {
            tapL += d1Mid + d1Late - d2Tap;
            tapR += -d1Late + d2Tap;
          } else {
            tapL += -d1Late + d2Tap;
            tapR += d1Mid + d1Late - d2Tap;
          }
        }

        plateDel1W[h] = plateDel1W[h] + 1 >= d1Sz ? 0 : plateDel1W[h] + 1;
        plateAp2W[h] = plateAp2W[h] + 1 >= ap2Sz ? 0 : plateAp2W[h] + 1;
        plateDel2W[h] = plateDel2W[h] + 1 >= d2Sz ? 0 : plateDel2W[h] + 1;
      }
      plateCross[0] = static_cast<float>(nextCross[0]);
      plateCross[1] = static_cast<float>(nextCross[1]);

      const double wet = wetBase * stepFade();
      left[offset + s] = static_cast<float>(xl * dry + tapL * outScale * wet);
      right[offset + s] = static_cast<float>(xr * dry + tapR * outScale * wet);
    }

    settle(platePreLen, platePreTarget, platePreStep, 2);
    settle(plateDel1Len, plateDel1Target, plateDel1Step, 2);
    settle(plateDel2Len, plateDel2Target, plateDel2Step, 2);
  }

  void processOort(float* left, float* right, int offset, int n, double mix) DSP_NONBLOCKING {
    const WetDryGains xfade = wetDryGains(mix);
    const double wetBase = xfade.wet * OORT_WET_GAIN;
    const double dry = xfade.dry;
    const double airA = oortAirCoef;
    const double lowA = oortLowCoef;
    const double envA = oortEnvCoef;
    const double bloomG = oortBloomG;
    const double bloomTailG = bloomG * 0.90;
    const double modSamples = oortModSamples;
    const double outScale = (oortNorm * 1.45) / std::sqrt(static_cast<double>(LINES) * 0.5);
    const double bloomScale = OORT_BLOOM_TAP * std::max(oortNorm, 0.35);
    const int preSz = static_cast<int>(oortPreDel[0].size());

    glide(oortLen, oortTarget, oortStep, LINES, n);

    for (int s = 0; s < n; s++) {
      const double xl = left[offset + s];
      const double xr = right[offset + s];
      const double rawIn[2] = {xl, xr};
      double diffused[2];

      // True-stereo Crossover -> 60 ms pre-delay -> Size-scaled 6-stage bloom diffusers (60..300 ms).
      for (int c = 0; c < 2; c++) {
        const double hp = oortHighPass[c][1].high(oortHighPass[c][0].high(rawIn[c], highCoef), highCoef);
        int preR = oortPreW[c] - oortPreLen;
        if (preR < 0) preR += preSz;
        double x = oortPreDel[c][preR];
        oortPreDel[c][oortPreW[c]] = static_cast<float>(hp);
        oortPreW[c] = oortPreW[c] + 1 >= preSz ? 0 : oortPreW[c] + 1;

        for (int i = 0; i < OORT_IN_APS; i++) {
          const int sz = static_cast<int>(oortInAp[c][i].size());
          int r = oortInApW[c][i] - oortInApLen[c][i];
          if (r < 0) r += sz;
          const double gAp = i < 4 ? bloomG : bloomTailG;
          const double d = oortInAp[c][i][r];
          const double v = x - gAp * d;
          oortInAp[c][i][oortInApW[c][i]] = static_cast<float>(v);
          oortInApW[c][i] = oortInApW[c][i] + 1 >= sz ? 0 : oortInApW[c][i] + 1;
          x = d + gAp * v;
        }
        diffused[c] = x;
      }

      // Linear RMS tank-energy stabilization: new notes enter with full presence while excess tank energy eases gently.
      const double excess = std::max(0.0, oortEnergy - OORT_TARGET_ENERGY);
      const double fbDuck = clamp(1.0 / (1.0 + 0.035 * excess), 0.92, 1.0);
      const double inScale = 0.50 / (1.0 + 0.12 * oortEnergy);
      const double injectL = diffused[0] * inScale;
      const double injectR = diffused[1] * inScale;

      double z[LINES];
      double sum = 0, tailL = 0, tailR = 0, sampleSq = 0;
      for (int i = 0; i < LINES; i++) {
        const int sz = static_cast<int>(oortLine[i].size());
        const double baseLen = static_cast<double>(oortLen[i]) + oortStep[i];
        oortLen[i] = static_cast<float>(baseLen);
        oortLfoPhase[i] += oortLfoInc[i];
        if (oortLfoPhase[i] >= 2.0 * PI) oortLfoPhase[i] -= 2.0 * PI;
        const double modLen = clamp(baseLen + std::sin(oortLfoPhase[i]) * modSamples, 1.0, sz - 3.0);
        double sig = read(oortLine[i].data(), sz, oortW[i], modLen);

        // In-loop vapor allpass multiplies echo density smoothly by 300..500 ms.
        const int apSz = static_cast<int>(oortLoopAp[i].size());
        int apR = oortLoopApW[i] - oortLoopApLen[i];
        if (apR < 0) apR += apSz;
        const double apD = oortLoopAp[i][apR];
        const double apV = sig - OORT_LOOP_AP_G * apD;
        oortLoopAp[i][oortLoopApW[i]] = static_cast<float>(apV);
        oortLoopApW[i] = oortLoopApW[i] + 1 >= apSz ? 0 : oortLoopApW[i] + 1;
        sig = apD + OORT_LOOP_AP_G * apV;

        // Size-coupled 6..10 kHz air low-pass + static 100 Hz low-shelf cut + DC blocker.
        oortAir[i] = static_cast<float>(oortAir[i] + airA * (sig - oortAir[i]));
        oortLow[i] = static_cast<float>(oortLow[i] + lowA * (oortAir[i] - oortLow[i]));
        const double shelved = oortAir[i] - OORT_LOW_SHELF_CUT * oortLow[i];
        const double dc = shelved - oortDcX[i] + 0.9995 * oortDcY[i];
        oortDcX[i] = static_cast<float>(shelved);
        oortDcY[i] = static_cast<float>(dc);

        z[i] = dc * oortGain[i] * fbDuck;
        sum += z[i];
        sampleSq += dc * dc;
        if (i < 4) tailL += dc * SIGN_LEFT[i];
        else tailR += dc * SIGN_LEFT[i];
      }
      oortEnergy += envA * (sampleSq / LINES - oortEnergy);

      const double h = (2.0 / LINES) * sum;
      for (int i = 0; i < LINES; i++) {
        const int sz = static_cast<int>(oortLine[i].size());
        const double inj = (i < 4 ? injectL : injectR) * SIGN_LEFT[i];
        const double mixed = z[i] - h + inj;
        const double limited = std::tanh(mixed / OORT_CEILING) * OORT_CEILING;
        oortLine[i][oortW[i]] = static_cast<float>(limited);
        oortW[i] = oortW[i] + 1 >= sz ? 0 : oortW[i] + 1;
      }

      const double wet = wetBase * stepFade();
      const double wetL = tailL * outScale + diffused[0] * bloomScale;
      const double wetR = tailR * outScale + diffused[1] * bloomScale;
      left[offset + s] = static_cast<float>(xl * dry + wetL * wet);
      right[offset + s] = static_cast<float>(xr * dry + wetR * wet);
    }

    settle(oortLen, oortTarget, oortStep, LINES);
  }

  static double roomPlacementBlend(double sNorm) noexcept { return 1.0 - std::pow(1.0 - sNorm, 2.5); }

  void buildTapSet(const double srcFrac[3], const double lisFrac[3], Tap out[TAPS]) noexcept {
    double src[3], lis[3];
    for (int k = 0; k < 3; k++) {
      src[k] = srcFrac[k] * ROOM_SHAPE[k];
      lis[k] = lisFrac[k] * ROOM_SHAPE[k];
    }
    const double direct = distance(src, lis);
    int count = 0;
    double first = 1e9;
    double dist[TAPS] = {};
    double across[TAPS] = {};
    for (int p = 0; p < 8; p++) {
      const int px = p & 1, py = (p >> 1) & 1, pz = (p >> 2) & 1;
      for (int mx = -2; mx <= 2; mx++)
        for (int my = -2; my <= 2; my++)
          for (int mz = -2; mz <= 2; mz++) {
            const int order = std::abs(mx - px) + std::abs(mx) + std::abs(my - py) + std::abs(my) + std::abs(mz - pz) + std::abs(mz);
            if (order < 1 || order > 2 || count >= TAPS) continue;
            const double image[3] = {(1 - 2 * px) * src[0] + 2 * mx * ROOM_SHAPE[0], (1 - 2 * py) * src[1] + 2 * my * ROOM_SHAPE[1],
                                     (1 - 2 * pz) * src[2] + 2 * mz * ROOM_SHAPE[2]};
            dist[count] = distance(image, lis);
            across[count] = (image[1] - lis[1]) / dist[count];
            first = std::min(first, dist[count]);
            count++;
          }
    }
    for (int i = 0; i < count; i++) {
      const double angle = (clamp(across[i], -1, 1) + 1) * (PI / 4);
      out[i] = {(dist[i] - direct) / SPEED_OF_SOUND, first / dist[i], std::cos(angle), std::sin(angle)};
    }
  }

  /** Dual-source image sources of order 1 and 2 in a 1 m room for close-mic'd and mid-room placements. */
  void buildTaps() noexcept {
    for (int c = 0; c < 2; c++) {
      buildTapSet(ROOM_CLOSE_SRC[c], ROOM_CLOSE_LIS, roomTaps[0][c]);
      buildTapSet(ROOM_MID_SRC[c], ROOM_MID_LIS, roomTaps[1][c]);
    }
  }

  static double distance(const double* a, const double* b) noexcept {
    const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  static double tailSeconds(double size) noexcept {
    const double l = ROOM_SHAPE[0] * size, w = ROOM_SHAPE[1] * size, h = ROOM_SHAPE[2] * size;
    const double path = (4 * l * w * h) / (2 * (l * w + l * h + w * h));
    return std::max(path / SPEED_OF_SOUND, TAIL_MIN_S);
  }

  static double loss(double seconds, double t60) noexcept { return std::pow(10.0, (-3 * seconds) / t60); }

  static void glide(float* len, const float* target, float* step, int count, int n) noexcept {
    for (int k = 0; k < count; k++) {
      const double d = (static_cast<double>(target[k]) - len[k]) / n;
      step[k] = static_cast<float>(d > SLEW ? SLEW : d < -SLEW ? -SLEW : d);
    }
  }

  static void settle(float* len, const float* target, const float* step, int count) noexcept {
    for (int k = 0; k < count; k++) {
      const double s = step[k];
      if (s > -SLEW && s < SLEW) len[k] = target[k];
    }
  }

  static double clampLen(double len, std::size_t lineLength) noexcept {
    const double most = static_cast<double>(lineLength) - 3;
    return len < 1 ? 1 : len > most ? most : len;
  }

  static double read(const float* line, int length, int w, double len) noexcept {
    double pos = w - len;
    if (pos < 0) pos += length;
    const int i0 = static_cast<int>(pos);
    const double frac = pos - i0;
    const int i1 = i0 + 1 >= length ? 0 : i0 + 1;
    return line[i0] + (static_cast<double>(line[i1]) - line[i0]) * frac;
  }

  static double readCubic(const float* line, int length, int w, double len) noexcept {
    double pos = w - len;
    if (pos < 0) pos += length;
    const int i0 = static_cast<int>(pos);
    const double t = pos - i0;
    const int im1 = i0 - 1 < 0 ? length - 1 : i0 - 1;
    const int i1 = i0 + 1 >= length ? 0 : i0 + 1;
    const int i2 = i1 + 1 >= length ? 0 : i1 + 1;
    const double xm1 = line[im1], x0 = line[i0], x1 = line[i1], x2 = line[i2];
    const double c1 = 0.5 * (x1 - xm1);
    const double c2 = xm1 - 2.5 * x0 + 2.0 * x1 - 0.5 * x2;
    const double c3 = 0.5 * (x2 - xm1) + 1.5 * (x0 - x1);
    return ((c3 * t + c2) * t + c1) * t + x0;
  }
};

}  // namespace dsp
