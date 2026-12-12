/**
 * motion.kfo and motion.ktt in the engine: every KFO, KTT and SOLOKFO of a project played from tables the engine
 * generator bakes (src/shared/kfo-tables.js), moving the handles they drive and setting the parameters those handles'
 * paths set.
 *
 * - A **player** (MotionPlayer.hpp) is a KFO — linked to a motion.kfo block, whose period, direction, depth, phase and
 *   play params set how it plays (kfoTick), or free, playing its motion at its own length — or a handle's SOLOKFO, or
 *   a Flight KFO, which has no motion of its own: its point is a Gap Flight's ball (seq.gap-flight; setFlight, said
 *   by the host before each process), and it drives its targets for as long as there is a ball, whatever play says.
 *   The page sets its play, slot and recording params (levels: a change plays, stops or selects) and sends its takes
 *   (setTake); a linked KFO also starts or stops when its block's play param changes (or starts at once when it is
 *   on from the start), unless a take is under way.
 * - A **KTT** (kinetic triggered trajectory, kind Triggered) is a KFO that traces its motion once each time its trigger
 *   fires, over its motion.ktt block's speed (KttSettings; unlinked, the part's defaults), then lets its targets go. Its
 *   play arms it: a KTT that does not play takes no trigger. Its trigger is the page's `source` param (KTT_SOURCE_*):
 *   the keys (keyEdge: the first key down and, with Trigger on Retrigger, every new key; the last key up), a Shared or
 *   Global LFO (setLfoWaves: its wave crossing its middle going up, or coming down), or none; its block's `fire` param
 *   fires it whatever its source (going on, or off). Its edge says which of those fire it, its mode whether a trigger
 *   during a trace starts it again (Retrigger) or waits for it to end (CurrentOverride).
 * - A **SOLOKFO** takes a KFO's or a KTT's settings from the page's own params, having no block: its type param says which
 *   it plays as, and the block params of its spec are the page's. Its period param at 0 is its motion's own length.
 * - A **target** is a handle a player may drive, with its own on and rotation params (a KFO's target list in mod
 *   mode); a SOLOKFO has one, its own handle, turned by the player's rotation param.
 * - A **handle** knows where it is (the page's HANDLE.<handle>.x/y params, or where a player last put it) and its
 *   **entries**: each path its point moves, read (HandleReading; a zone path through its ZoneSpec in `zones`) and
 *   landed on a parameter (SlotFeel).
 *
 * Each block, every playing player advances, turns its point by each target's rotation, scales it by depth around
 * where the handle rested when playback started (kfoDepthPoint; the rest is taken the first block depth is below 1),
 * and drives the handle: each entry's value goes to `apply(param, value)`. A parameter driven this block is **owned**:
 * the host's own setParam for it only keeps the value underneath (owns()), and when no player drives it any more its
 * kept value is applied again. Players run in table order, KFOs before SOLOKFOs, so the last one to drive a handle wins.
 *
 * The page draws what the engine plays from watch(): each player's point and whether it plays, and each handle's point
 * and whether a player drove it.
 */
#pragma once

#include <algorithm>
#include <vector>

#include "HandleFeel.hpp"
#include "MotionPlayer.hpp"

namespace dsp {

enum class KfoPlayerKind : int { Linked = 0, Free = 1, Solo = 2, Flight = 3, Triggered = 4 };

/** A KTT's trigger, its page's `source` param: the keys, none (its block's fire alone), or LFO k at KTT_SOURCE_LFO + k. */
constexpr int KTT_SOURCE_KEYS = 0;
constexpr int KTT_SOURCE_NONE = 1;
constexpr int KTT_SOURCE_LFO = 2;

/** One player. Param indices are into the engine's params; −1 when it has none. */
struct KfoPlayerSpec {
  int kind;       // KfoPlayerKind
  int family;     // MotionFamily
  double period;  // the built-in motion's period (slot 3), seconds
  int blockPeriod, blockDirection, blockDepth, blockPhase, blockPlay;  // a linked KFO's block params; a SOLOKFO's own (no play)
  int play, slot, recording, rotation;  // the page's levels; rotation: a SOLOKFO's
  int firstTarget, targetCount;
  int flight = -1;  // a Flight KFO's Gap Flight, by its place among them (the host's); −1: none
  // A KTT's: its block's speed, mode, edge and fire params (blockDirection and blockDepth are its direction and depth),
  // and the page's source param (KTT_SOURCE_*).
  // A SOLOKFO's too (no fire).
  int speed = -1, mode = -1, edge = -1, fire = -1, source = -1;
  int type = -1;  // a SOLOKFO's type param: on, it plays as a KTT
};

struct KfoTargetSpec {
  int handle;
  int on;        // −1: always on
  int rotation;  // −1: the player's
};

struct KfoHandleSpec {
  int x, y;  // HANDLE.<handle>.x / .y
  int firstEntry, entryCount;
};

struct KfoEntrySpec {
  int param;
  HandleReading reading;
  SlotFeel feel;
};

struct KfoTables {
  const KfoPlayerSpec* players;
  int playerCount;
  const KfoTargetSpec* targets;
  int targetCount;
  const KfoHandleSpec* handles;
  int handleCount;
  const KfoEntrySpec* entries;
  int entryCount;
  int paramCount;
  const ZoneSpec* zones = nullptr;  // a Zone reading's c0 indexes these
  int zoneCount = 0;
  int lfoCount = 0;  // the LFOs a KTT may follow (setLfoWaves), in the order its source names them
};

/** What watch() reports per player and per handle: x, y, and playing (a player) or driven (a handle). */
constexpr int KFO_WATCH_FIELDS = 3;

class KfoHost {
 public:
  /** Allocates every player and every per-handle and per-param list. */
  void prepare(const KfoTables& tables, double sampleRate) {
    t = &tables;
    this->sampleRate = sampleRate > 0 ? sampleRate : 48000;
    players.assign(static_cast<std::size_t>(tables.playerCount), MotionPlayer());
    for (int p = 0; p < tables.playerCount; p++) players[p].prepare(static_cast<MotionFamily>(tables.players[p].family), tables.players[p].period, triggered(tables.players[p]) ? MotionBuiltin::Coaster : MotionBuiltin::Circle);
    lastPlay.assign(tables.playerCount, -1);
    lastSlot.assign(tables.playerCount, -1);
    lastBlockPlay.assign(tables.playerCount, 0);  // a block's play starts a KFO when on; off at the start stops nothing
    flightOn.assign(tables.playerCount, 0);
    flightPoint.assign(tables.playerCount, MotionPoint{});
    wasPlaying.assign(tables.playerCount, 0);
    last.assign(tables.playerCount, MotionPoint{});
    rest.assign(tables.targetCount, MotionPoint{});
    restValid.assign(tables.targetCount, 0);
    point.assign(tables.handleCount, MotionPoint{});
    driven.assign(tables.handleCount, 0);
    wasDriven.assign(tables.handleCount, 0);
    owned.assign(tables.paramCount, 0);
    ownedNow.assign(tables.paramCount, 0);
    tracing.assign(tables.playerCount, 0);
    traceAt.assign(tables.playerCount, 0.0);
    lastFire.assign(tables.playerCount, 0);  // a fire param on from the start fires once
    const std::size_t lfos = static_cast<std::size_t>(std::max(0, tables.lfoCount));
    lfoWave.assign(lfos, 0.0);
    lfoKnown.assign(lfos, 0);
    lfoUp.assign(lfos, 0);
    lfoDown.assign(lfos, 0);
    keyPresses = keyReleases = 0;
  }

  /** A key edge for the KTTs on the keys: `press` the first key down (or a new one, with Trigger on Retrigger), else the last key up. */
  void keyEdge(bool press) noexcept { (press ? keyPresses : keyReleases)++; }

  /**
   * The LFOs' waves now (0…1, the shape before its window: lfoWave), `count` of them in the tables' order (lfoCount): a
   * wave crossing 0.5 going up since the last call is an LFO press for the next process, coming down a release.
   */
  void setLfoWaves(const double* waves, int count) noexcept {
    const int n = std::min(count, static_cast<int>(lfoWave.size()));
    for (int k = 0; k < n; k++) {
      const double now = waves[k];
      if (lfoKnown[k]) {
        if (lfoWave[k] < 0.5 && now >= 0.5) lfoUp[k]++;
        else if (lfoWave[k] >= 0.5 && now < 0.5) lfoDown[k]++;
      }
      lfoWave[k] = now;
      lfoKnown[k] = 1;
    }
  }

  /** Whether player `player` is a KTT tracing now. */
  bool isTracing(int player) const noexcept { return player >= 0 && player < static_cast<int>(tracing.size()) && tracing[player]; }

  /** Whether a player drives `param` now: setParam then only keeps its value for when none does. */
  bool owns(int param) const noexcept { return param >= 0 && param < static_cast<int>(owned.size()) && owned[param]; }

  /** A take into player `player`'s slot 1…3 (MotionPlayer::setTake). */
  void setTake(int player, int slot, const float* xy, int count) noexcept {
    if (player < 0 || player >= static_cast<int>(players.size())) return;
    players[player].setTake(slot, xy, count);
    if (solo(t->players[player]) && slot == players[player].slot()) players[player].restartLoop();
  }

  /** Where a Flight KFO's ball is now (x across its gap, y down the field, 0…1), or that there is none (`on` false): it then drives nothing. */
  void setFlight(int player, bool on, double x, double y) noexcept {
    if (player < 0 || player >= static_cast<int>(flightOn.size())) return;
    flightOn[player] = on ? 1 : 0;
    flightPoint[player] = {std::clamp(x, 0.0, 1.0), std::clamp(y, 0.0, 1.0)};
  }

  /** Advances every player by n samples, given the engine's param values, and applies what they drive. */
  template <class Apply>
  void process(int n, const double* values, Apply&& apply) noexcept {
    if (!t) return;
    const double dt = n / sampleRate;
    const auto consumeEdges = [this] {
      keyPresses = keyReleases = 0;
      std::fill(lfoUp.begin(), lfoUp.end(), 0);
      std::fill(lfoDown.begin(), lfoDown.end(), 0);
    };
    std::fill(ownedNow.begin(), ownedNow.end(), 0);
    std::swap(driven, wasDriven);
    std::fill(driven.begin(), driven.end(), 0);
    for (int p = 0; p < t->playerCount; p++) {
      const KfoPlayerSpec& spec = t->players[p];
      MotionPlayer& player = players[p];
      if (spec.kind == static_cast<int>(KfoPlayerKind::Flight)) {
        if (!flightOn[p]) continue;
        last[p] = flightPoint[p];
        const MotionFamily family = static_cast<MotionFamily>(spec.family);
        for (int k = 0; k < spec.targetCount; k++) {
          const KfoTargetSpec& ts = t->targets[spec.firstTarget + k];
          if (ts.on >= 0 && at(values, ts.on) < 0.5) continue;
          drive(ts.handle, rotateMotionPoint(family, flightPoint[p], at(values, ts.rotation >= 0 ? ts.rotation : spec.rotation)), apply);
        }
        continue;
      }
      const bool recording = at(values, spec.recording) >= 0.5, own = solo(spec), ktt = triggered(spec) || (own && at(values, spec.type) >= 0.5);
      if (own) player.setBuiltin(ktt ? MotionBuiltin::Coaster : MotionBuiltin::Circle);
      const int slot = static_cast<int>(roundHalfUp(at(values, spec.slot, BUILTIN_SLOT)));
      if (slot != lastSlot[p]) { player.select(slot); lastSlot[p] = slot; if (own) player.restartLoop(); }
      const int play = at(values, spec.play) >= 0.5 ? 1 : 0;
      if (play != lastPlay[p]) { player.setPlaying(play); lastPlay[p] = play; }
      // A SOLOKFO switched to a KTT, or back, takes its handle's rest afresh when it next plays.
      if (ktt) { if (own) wasPlaying[p] = 0; trace(p, spec, recording, dt, values, apply); continue; }
      tracing[p] = 0;
      const bool linked = spec.kind == static_cast<int>(KfoPlayerKind::Linked);
      KfoSettings settings;
      if (linked) {
        settings = kfoSettings(at(values, spec.blockPeriod, MOTION_PERIOD_DEFAULT), at(values, spec.blockDirection), at(values, spec.blockDepth, 1), at(values, spec.blockPhase), at(values, spec.blockPlay));
        const int blockPlay = settings.play ? 1 : 0;
        if (blockPlay != lastBlockPlay[p]) { lastBlockPlay[p] = blockPlay; if (!recording) player.setPlaying(settings.play); }
      }
      if (own) {
        const double period = at(values, spec.blockPeriod);
        settings = kfoSettings(period, at(values, spec.blockDirection), at(values, spec.blockDepth, 1), at(values, spec.blockPhase), 0);
        if (!(period > 0)) settings.period = std::max(1.0 / MOTION_SAMPLE_RATE, player.motionSeconds());
      }
      if (recording) { wasPlaying[p] = 0; continue; }
      if (player.isPlaying() && !wasPlaying[p]) for (int k = 0; k < spec.targetCount; k++) restValid[spec.firstTarget + k] = 0;
      wasPlaying[p] = player.isPlaying() ? 1 : 0;
      MotionPoint moved;
      if (!(linked || own ? player.kfoTick(dt, settings, moved) : player.tick(dt, moved))) continue;
      last[p] = moved;
      driveTargets(spec, moved, settings.depth, values, apply);
    }
    consumeEdges();
    for (int i = 0; i < t->paramCount; i++) if (owned[i] && !ownedNow[i]) apply(i, values[i]);
    std::swap(owned, ownedNow);
  }

  /** How many values watch() writes: KFO_WATCH_FIELDS per player, then per handle. */
  int watchCount() const noexcept { return t ? KFO_WATCH_FIELDS * (t->playerCount + t->handleCount) : 0; }

  /** Each player's x, y and playing (1/0), then each handle's x, y and driven (1/0); returns how many it wrote. */
  int watch(float* out, int capacity) const noexcept {
    if (!t || !out) return 0;
    int k = 0;
    const auto put = [&](double v) { if (k < capacity) out[k] = static_cast<float>(v); k++; };
    for (int p = 0; p < t->playerCount; p++) { put(last[p].x); put(last[p].y); put(players[p].isPlaying() || flightOn[p] ? 1 : 0); }
    for (int h = 0; h < t->handleCount; h++) { put(point[h].x); put(point[h].y); put(driven[h] || wasDriven[h] ? 1 : 0); }
    return std::min(k, capacity);
  }

 private:
  static double at(const double* values, int index, double fallback = 0) noexcept { return index >= 0 ? values[index] : fallback; }
  static bool solo(const KfoPlayerSpec& spec) noexcept { return spec.kind == static_cast<int>(KfoPlayerKind::Solo); }
  static bool triggered(const KfoPlayerSpec& spec) noexcept { return spec.kind == static_cast<int>(KfoPlayerKind::Triggered); }

  /** Turns `moved` for each target that is on, scales it by depth around where that target's handle rested, and drives it. */
  template <class Apply>
  void driveTargets(const KfoPlayerSpec& spec, MotionPoint moved, double depth, const double* values, Apply& apply) noexcept {
    const MotionFamily family = static_cast<MotionFamily>(spec.family);
    for (int k = 0; k < spec.targetCount; k++) {
      const int target = spec.firstTarget + k;
      const KfoTargetSpec& ts = t->targets[target];
      if (ts.on >= 0 && at(values, ts.on) < 0.5) continue;
      MotionPoint q = rotateMotionPoint(family, moved, at(values, ts.rotation >= 0 ? ts.rotation : spec.rotation));
      if (depth < 1) {
        if (!restValid[target]) { rest[target] = handlePoint(ts.handle, values); restValid[target] = 1; }
        q = kfoDepthPoint(q, rest[target], depth);
      }
      drive(ts.handle, q, apply);
    }
  }

  /**
   * A KTT's block: the edges its trigger and its fire param made since the last one fire it (as its edge and mode say,
   * and only while it plays and records no take); a trace under way drives its targets at its point and moves on by
   * dt / its speed, and the block it reaches its end drives the end point and stops.
   */
  template <class Apply>
  void trace(int p, const KfoPlayerSpec& spec, bool recording, double dt, const double* values, Apply& apply) noexcept {
    MotionPlayer& player = players[p];
    const KttSettings s = kttSettings(at(values, spec.speed, KTT_SPEED_DEFAULT_MS), at(values, spec.blockDirection), at(values, spec.blockDepth, 1), at(values, spec.mode), at(values, spec.edge));
    int presses = 0, releases = 0;
    const int source = static_cast<int>(roundHalfUp(at(values, spec.source, KTT_SOURCE_KEYS)));
    if (source == KTT_SOURCE_KEYS) { presses += keyPresses; releases += keyReleases; }
    const int lfo = source - KTT_SOURCE_LFO;
    if (lfo >= 0 && lfo < static_cast<int>(lfoUp.size())) { presses += lfoUp[lfo]; releases += lfoDown[lfo]; }
    const int fire = at(values, spec.fire) >= 0.5 ? 1 : 0;
    if (fire != lastFire[p]) { (fire ? presses : releases)++; lastFire[p] = fire; }
    if (recording || !player.isPlaying()) { tracing[p] = 0; wasPlaying[p] = 0; return; }
    const int fires = s.edge == KttEdge::Press ? presses : s.edge == KttEdge::Release ? releases : presses + releases;
    if (fires > 0 && (!tracing[p] || s.mode == KttMode::Retrigger)) {
      // A trace from rest takes the targets' rests afresh; one started again keeps the rests it had.
      if (!tracing[p]) for (int k = 0; k < spec.targetCount; k++) restValid[spec.firstTarget + k] = 0;
      tracing[p] = 1;
      traceAt[p] = 0;
    }
    if (!tracing[p]) return;
    MotionPoint moved;
    if (!player.traceAt(kttTraceU(traceAt[p], s.direction), moved)) { tracing[p] = 0; return; }
    last[p] = moved;
    driveTargets(spec, moved, s.depth, values, apply);
    if (traceAt[p] >= 1) tracing[p] = 0;
    else traceAt[p] = traceAt[p] + dt / s.seconds > 1 - 1e-9 ? 1.0 : traceAt[p] + dt / s.seconds;  // a step that lands on the end by rounding is the end
  }

  /** Where handle h is: where a player put it last block or this one, else where the page says. */
  MotionPoint handlePoint(int h, const double* values) const noexcept {
    if (driven[h] || wasDriven[h]) return point[h];
    const KfoHandleSpec& spec = t->handles[h];
    return {at(values, spec.x, 0.5), at(values, spec.y, 0.5)};
  }

  /** A path's value at q: a zone path through its zone table, any other through handleReadingAt. */
  double readingAt(const HandleReading& r, MotionPoint q) const noexcept {
    if (r.kind != static_cast<int>(ReadingKind::Zone)) return handleReadingAt(r, q.x, q.y);
    const int z = static_cast<int>(r.c[0]);
    return z >= 0 && z < t->zoneCount ? zoneReadingAt(t->zones[z], q.x, q.y) : 0;
  }

  template <class Apply>
  void drive(int h, MotionPoint q, Apply& apply) noexcept {
    point[h] = q;
    driven[h] = 1;
    const KfoHandleSpec& spec = t->handles[h];
    for (int e = spec.firstEntry; e < spec.firstEntry + spec.entryCount; e++) {
      const KfoEntrySpec& entry = t->entries[e];
      apply(entry.param, slotValue(entry.feel, readingAt(entry.reading, q)));
      ownedNow[entry.param] = 1;
    }
  }

  const KfoTables* t = nullptr;
  double sampleRate = 48000;
  std::vector<MotionPlayer> players;
  std::vector<int> lastPlay, lastSlot, lastBlockPlay;
  std::vector<char> wasPlaying;
  std::vector<MotionPoint> last, rest, point;
  std::vector<char> restValid, driven, wasDriven, owned, ownedNow;
  /** Each Flight KFO's ball: whether there is one, and where (setFlight). */
  std::vector<char> flightOn;
  std::vector<MotionPoint> flightPoint;
  /** Each KTT: whether it traces, how far through (0…1 of its speed), and its fire param last block. */
  std::vector<char> tracing;
  std::vector<double> traceAt;
  std::vector<int> lastFire;
  /** The key edges since the last process (keyEdge), and each LFO's wave and its crossings since then (setLfoWaves). */
  int keyPresses = 0, keyReleases = 0;
  std::vector<double> lfoWave;
  std::vector<char> lfoKnown;
  std::vector<int> lfoUp, lfoDown;
};

}  // namespace dsp
