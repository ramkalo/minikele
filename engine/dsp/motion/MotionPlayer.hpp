/**
 * A motion player: what one KFO or SOLOKFO plays. A motion is points on a 50-per-second grid in the handle's own 0…1
 * square, looping from its last point back to its first; a player keeps three slots of them (a slot left empty plays
 * nothing, except slot 3, which plays the built-in motion: a circle for a quad, the incircle for a triangle) and plays
 * the selected one.
 *
 * - tick(dt): a SOLOKFO or a KFO with no block plays the motion at its own length.
 * - kfoTick(dt, settings): a KFO linked to a motion.kfo block plays one loop per `period` whatever the motion's
 *   length, read from `phase` on, forward, reverse, or ping-pong (forward then back, one period each way, turning at the
 *   last point).
 * - traceAt(u, out): a KTT (motion.ktt) reads the motion once, from its first point (u 0) to its last (u 1), with no
 *   loop back; KfoHost times the trace and fires it. A KTT's built-in motion is the roller coaster (KTT_COASTER).
 * - rotateMotionPoint turns a point by whole corners of its family; kfoDepthPoint scales it around a rest point.
 *
 * The page records the takes (from the finger) and sends each one here (setTake). Every buffer is allocated in
 * prepare(); nothing on the audio path allocates.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "../util/math.hpp"

namespace dsp {

constexpr int MOTION_SAMPLE_RATE = 50;
constexpr int MOTION_MAX_SECONDS = 20;
constexpr int MOTION_MAX_SAMPLES = MOTION_MAX_SECONDS * MOTION_SAMPLE_RATE;
constexpr int MOTION_SLOTS = 3;
/** The slot that plays the built-in motion until a take replaces it. */
constexpr int BUILTIN_SLOT = 3;
constexpr double MOTION_PERIOD_MIN = 0.5;
constexpr double MOTION_PERIOD_MAX = 20;
constexpr double MOTION_PERIOD_DEFAULT = 4;

enum class MotionFamily : int { Quad = 0, Triangle = 1 };
/** Which built-in motion slot 3 holds: a KFO's circle, or a KTT's roller coaster. */
enum class MotionBuiltin : int { Circle = 0, Coaster = 1 };
constexpr int MOTION_BUILTINS = 2;
enum class KfoDirection : int { Forward = 0, Reverse = 1, PingPong = 2 };

struct MotionPoint {
  double x = 0.5;
  double y = 0.5;
};

/** A motion.kfo block's settings, from its params (kfoSettings clamps them). */
struct KfoSettings {
  double period = MOTION_PERIOD_DEFAULT;
  KfoDirection direction = KfoDirection::Forward;
  double depth = 1;
  double phase = 0;
  bool play = false;
};

/** The block's param values (period, direction, depth, phase, play) clamped to their ranges. */
inline KfoSettings kfoSettings(double period, double direction, double depth, double phase, double play) noexcept {
  KfoSettings s;
  s.period = clamp(std::isfinite(period) ? period : MOTION_PERIOD_DEFAULT, MOTION_PERIOD_MIN, MOTION_PERIOD_MAX);
  s.direction = static_cast<KfoDirection>(static_cast<int>(clamp(roundHalfUp(std::isfinite(direction) ? direction : 0), 0, 2)));
  s.depth = clamp(std::isfinite(depth) ? depth : 1, 0, 1);
  s.phase = clamp(std::isfinite(phase) ? phase : 0, 0, 1);
  s.play = std::isfinite(play) && play >= 0.5;
  return s;
}

/** A KTT's (motion.ktt) speed: how long one trace takes, in ms. */
constexpr double KTT_SPEED_MIN_MS = 50;
constexpr double KTT_SPEED_MAX_MS = 20000;
constexpr double KTT_SPEED_DEFAULT_MS = 1000;
/** Retrigger: a trigger during a trace starts it again. CurrentOverride: the trace under way runs out, and triggers wait for it. */
enum class KttMode : int { Retrigger = 0, CurrentOverride = 1 };
/** Which way of its trigger fires a KTT: going down (a key pressed), coming up (released), or both. */
enum class KttEdge : int { Press = 0, Release = 1, Both = 2 };

/** A motion.ktt block's settings, from its params (kttSettings clamps them). Direction and depth are a KFO's. */
struct KttSettings {
  double seconds = KTT_SPEED_DEFAULT_MS / 1000;
  KfoDirection direction = KfoDirection::Forward;
  double depth = 1;
  KttMode mode = KttMode::Retrigger;
  KttEdge edge = KttEdge::Press;
};

/** The block's param values (speed in ms, direction, depth, mode, edge) clamped to their ranges. */
inline KttSettings kttSettings(double speedMs, double direction, double depth, double mode, double edge) noexcept {
  KttSettings s;
  s.seconds = clamp(std::isfinite(speedMs) ? speedMs : KTT_SPEED_DEFAULT_MS, KTT_SPEED_MIN_MS, KTT_SPEED_MAX_MS) / 1000;
  s.direction = static_cast<KfoDirection>(static_cast<int>(clamp(roundHalfUp(std::isfinite(direction) ? direction : 0), 0, 2)));
  s.depth = clamp(std::isfinite(depth) ? depth : 1, 0, 1);
  s.mode = static_cast<KttMode>(static_cast<int>(clamp(roundHalfUp(std::isfinite(mode) ? mode : 0), 0, 1)));
  s.edge = static_cast<KttEdge>(static_cast<int>(clamp(roundHalfUp(std::isfinite(edge) ? edge : 0), 0, 2)));
  return s;
}

/** Where a KTT's trace `at` (0…1 of its time) reads its motion: forward, backward, or there and back within the one time. */
inline double kttTraceU(double at, KfoDirection direction) noexcept {
  at = clamp(at, 0, 1);
  if (direction == KfoDirection::Reverse) return 1 - at;
  if (direction == KfoDirection::PingPong) return at < 0.5 ? 2 * at : 2 - 2 * at;
  return at;
}

constexpr double TRIANGLE_HEIGHT = 0.86602540378443864676;  // √3 / 2

/** A point of the reference triangle → the triangle's gesture (u, v): p = apex·(1 − v) + (left·(1 − u) + right·u)·v. */
inline MotionPoint triangleGesturePoint(double x, double y) noexcept {
  const double v = clamp(y / TRIANGLE_HEIGHT, 0, 1);
  return {v > 1e-9 ? clamp((x - 0.5 * (1 - v)) / v, 0, 1) : 0.5, v};
}

/** How many points the built-in motion has at `period` seconds. */
inline int builtinMotionCount(double period) noexcept {
  const double p = clamp(std::isfinite(period) ? period : MOTION_PERIOD_DEFAULT, MOTION_PERIOD_MIN, MOTION_PERIOD_MAX);
  return std::max(2, static_cast<int>(roundHalfUp(p * MOTION_SAMPLE_RATE)));
}

/** Point `index` of `count` of the built-in motion: a circle about the middle (quad), or the triangle's incircle × .8. */
inline MotionPoint builtinMotionPoint(MotionFamily family, int index, int count) noexcept {
  const double phase = static_cast<double>(index) / count, angle = phase * 2 * PI;
  if (family == MotionFamily::Triangle) {
    const double radius = 0.8 * TRIANGLE_HEIGHT / 3, cy = 2 * TRIANGLE_HEIGHT / 3;
    return triangleGesturePoint(0.5 + radius * std::sin(angle), cy - radius * std::cos(angle));
  }
  return {0.5 + 0.35 * std::sin(angle), 0.5 - 0.35 * std::cos(angle)};
}

/**
 * A KTT's built-in motion (sketch SK056): a roller coaster from the lower left to the right, KTT_COASTER_COUNT points
 * (x, y pairs) evenly spaced along it in the quad's 0…1 square, y down. library/ui/motion.js KTT_COASTER holds the same
 * numbers (motion.test.js compares them).
 */
constexpr int KTT_COASTER_COUNT = 96;
constexpr float KTT_COASTER[2 * KTT_COASTER_COUNT] = {
    0.08, 0.826, 0.083, 0.795, 0.088, 0.764, 0.092, 0.733, 0.099, 0.703, 0.104, 0.672,
    0.11, 0.641, 0.115, 0.611, 0.121, 0.58, 0.126, 0.549, 0.131, 0.518, 0.138, 0.488,
    0.148, 0.458, 0.162, 0.43, 0.188, 0.415, 0.218, 0.414, 0.245, 0.43, 0.271, 0.448,
    0.284, 0.475, 0.294, 0.505, 0.301, 0.536, 0.307, 0.566, 0.314, 0.597, 0.321, 0.627,
    0.33, 0.657, 0.341, 0.687, 0.354, 0.715, 0.37, 0.742, 0.393, 0.762, 0.423, 0.773,
    0.454, 0.777, 0.485, 0.778, 0.514, 0.766, 0.536, 0.744, 0.556, 0.72, 0.575, 0.696,
    0.592, 0.669, 0.606, 0.641, 0.619, 0.613, 0.631, 0.584, 0.644, 0.555, 0.655, 0.526,
    0.666, 0.497, 0.676, 0.467, 0.686, 0.438, 0.695, 0.408, 0.702, 0.377, 0.709, 0.347,
    0.715, 0.316, 0.719, 0.285, 0.721, 0.254, 0.719, 0.223, 0.708, 0.193, 0.686, 0.174,
    0.658, 0.188, 0.63, 0.201, 0.609, 0.224, 0.596, 0.252, 0.585, 0.281, 0.577, 0.311,
    0.571, 0.342, 0.567, 0.373, 0.564, 0.404, 0.564, 0.436, 0.564, 0.467, 0.567, 0.498,
    0.57, 0.529, 0.574, 0.56, 0.581, 0.591, 0.591, 0.62, 0.603, 0.649, 0.615, 0.678,
    0.629, 0.706, 0.645, 0.733, 0.663, 0.758, 0.683, 0.782, 0.707, 0.802, 0.735, 0.816,
    0.766, 0.821, 0.797, 0.821, 0.829, 0.821, 0.859, 0.815, 0.886, 0.8, 0.899, 0.772,
    0.906, 0.741, 0.91, 0.71, 0.913, 0.679, 0.915, 0.648, 0.917, 0.617, 0.918, 0.586,
    0.92, 0.555, 0.92, 0.523, 0.918, 0.492, 0.917, 0.461, 0.916, 0.43, 0.915, 0.398,
};

/** Point `index` of the roller coaster for `family`: as drawn for a quad; for a triangle, inside the reference triangle's lower part. */
inline MotionPoint coasterMotionPoint(MotionFamily family, int index) noexcept {
  const double x = KTT_COASTER[2 * index], y = KTT_COASTER[2 * index + 1];
  if (family != MotionFamily::Triangle) return {x, y};
  return triangleGesturePoint(0.28 + (x - 0.08) / 0.84 * 0.44, TRIANGLE_HEIGHT * (0.5 + (y - 0.08) / 0.84 * 0.45));
}

/** Corner steps that bring a family's motion back to itself. */
inline int rotationSteps(MotionFamily family) noexcept { return family == MotionFamily::Triangle ? 3 : 4; }

/**
 * A point as a target turned by `rotation` corner steps sees it. Quad: one step is (x, y) → (1 − y, x). Triangle: the
 * corner weights (apex 1 − y, left y·(1 − x), right y·x) move one corner on, apex → right → left.
 */
inline MotionPoint rotateMotionPoint(MotionFamily family, MotionPoint point, double rotation) noexcept {
  const int n = rotationSteps(family), steps = ((static_cast<int>(roundHalfUp(std::isfinite(rotation) ? rotation : 0)) % n) + n) % n;
  double x = clamp(point.x, 0, 1), y = clamp(point.y, 0, 1);
  for (int step = 0; step < steps; step++) {
    if (family == MotionFamily::Triangle) {
      const double apex = 1 - y, left = y * (1 - x);
      y = clamp(1 - left, 0, 1);
      x = y > 1e-9 ? clamp(apex / y, 0, 1) : 0.5;
    } else {
      const double nx = 1 - y;
      y = x;
      x = nx;
    }
  }
  return {x, y};
}

/** A point scaled by `depth` around `rest` (where the handle sat when playback started); depth 1 leaves it. */
inline MotionPoint kfoDepthPoint(MotionPoint point, MotionPoint rest, double depth) noexcept {
  if (depth >= 1) return point;
  return {rest.x + (point.x - rest.x) * depth, rest.y + (point.y - rest.y) * depth};
}

/** The point of a motion `t` seconds in, looping; linear between points, and from the last back to the first. */
inline MotionPoint motionSampleAt(const float* xy, int count, double t) noexcept {
  if (count <= 0) return {};
  if (count == 1) return {xy[0], xy[1]};
  const double position = std::fmod(std::fmod(t * MOTION_SAMPLE_RATE, count) + count, count);
  const int index = static_cast<int>(std::floor(position)) % count, next = (index + 1) % count;
  const double fraction = position - std::floor(position);
  return {xy[2 * index] + (xy[2 * next] - xy[2 * index]) * fraction, xy[2 * index + 1] + (xy[2 * next + 1] - xy[2 * index + 1]) * fraction};
}

class MotionPlayer {
 public:
  /**
   * Allocates the slots and lays out the built-in motion for `family`: the circle at `builtinPeriod` seconds, or the
   * roller coaster (`kind` Coaster: a KTT's, whose length its speed sets). Both are laid out, so setBuiltin switches
   * between them while the engine runs (a SOLOKFO's type). Stopped, slot 3.
   */
  void prepare(MotionFamily family, double builtinPeriod, MotionBuiltin kind = MotionBuiltin::Circle) {
    this->family = family;
    for (auto& slot : slots) slot.assign(2 * MOTION_MAX_SAMPLES, 0.0f);
    for (int k = 0; k < MOTION_BUILTINS; k++) {
      const bool coaster = k == static_cast<int>(MotionBuiltin::Coaster);
      const int count = coaster ? KTT_COASTER_COUNT : std::min(MOTION_MAX_SAMPLES, builtinMotionCount(builtinPeriod));
      builtins[k].assign(2 * count, 0.0f);
      for (int i = 0; i < count; i++) {
        const MotionPoint p = coaster ? coasterMotionPoint(family, i) : builtinMotionPoint(family, i, count);
        builtins[k][2 * i] = static_cast<float>(p.x);
        builtins[k][2 * i + 1] = static_cast<float>(p.y);
      }
    }
    builtin = kind;
    std::fill(std::begin(counts), std::end(counts), 0);
    selected = BUILTIN_SLOT;
    playing = false;
    t = 0;
    loop = 0;
  }

  /** Which built-in motion slot 3 holds while no take is in it. */
  void setBuiltin(MotionBuiltin kind) noexcept { builtin = kind; }

  /** The selected slot's motion's own length, seconds; 0 when it is empty. */
  double motionSeconds() const noexcept {
    int count = 0;
    return motion(count) ? static_cast<double>(count) / MOTION_SAMPLE_RATE : 0;
  }

  /** Puts kfoTick's loop back to its beginning. */
  void restartLoop() noexcept { loop = 0; }

  /**
   * A take into slot 1…3: `count` points (x, y pairs in `xy`), at most MOTION_MAX_SAMPLES; fewer than two empty the
   * slot. The selected slot starts again from its beginning.
   */
  void setTake(int slot, const float* xy, int count) noexcept {
    if (slot < 1 || slot > MOTION_SLOTS || slots[slot - 1].empty()) return;
    count = std::clamp(count, 0, MOTION_MAX_SAMPLES);
    if (count < 2 || !xy) count = 0;
    for (int i = 0; i < 2 * count; i++) slots[slot - 1][i] = static_cast<float>(clamp(xy[i], 0, 1));
    counts[slot - 1] = count;
    if (slot == selected) t = 0;
    if (!filled(selected)) playing = false;
  }

  bool filled(int slot) const noexcept { return slot == BUILTIN_SLOT || (slot >= 1 && slot <= MOTION_SLOTS && counts[slot - 1] >= 2); }

  /** Selects slot 1…3: a new slot starts from its beginning; an empty one stops. */
  void select(int slot) noexcept {
    slot = std::clamp(slot, 1, MOTION_SLOTS);
    if (slot != selected) {
      selected = slot;
      t = 0;
    }
    if (!filled(slot)) playing = false;
  }

  int slot() const noexcept { return selected; }

  /** Plays or stops; an empty slot does not play. */
  void setPlaying(bool on) noexcept { playing = on && filled(selected); }
  bool isPlaying() const noexcept { return playing; }

  /** Advances by dt seconds at the motion's own length; false when not playing. */
  bool tick(double dt, MotionPoint& out) noexcept {
    int count = 0;
    const float* xy = motion(count);
    if (!playing || !xy) {
      playing = false;
      return false;
    }
    const double duration = static_cast<double>(count) / MOTION_SAMPLE_RATE;
    t = std::fmod(t + std::max(0.0, dt), duration);
    out = motionSampleAt(xy, count, t);
    return true;
  }

  /** Advances by dt seconds under a KFO block's settings: one loop per period, from phase on, in its direction. */
  bool kfoTick(double dt, const KfoSettings& s, MotionPoint& out) noexcept {
    int count = 0;
    const float* xy = motion(count);
    if (!playing || !xy) {
      playing = false;
      return false;
    }
    const bool pingPong = s.direction == KfoDirection::PingPong;
    const double span = pingPong ? 2 : 1;
    loop = std::fmod(std::fmod(loop + std::max(0.0, dt) / s.period, span) + span, span);
    const double at = std::fmod(loop + s.phase, span);
    const double u = s.direction == KfoDirection::Reverse ? 1 - at : at > 1 ? 2 - at : at;
    const double duration = static_cast<double>(count) / MOTION_SAMPLE_RATE;
    const double length = pingPong ? std::max(0.0, duration - 1.0 / MOTION_SAMPLE_RATE) : duration;
    out = motionSampleAt(xy, count, u * length);
    return true;
  }

  /**
   * A KTT's point `u` of the way through the selected slot's motion (0 its first point, 1 its last), read once with no
   * loop back to the first; false when the slot is empty. Takes no time: KfoHost moves `u`.
   */
  bool traceAt(double u, MotionPoint& out) const noexcept {
    int count = 0;
    const float* xy = motion(count);
    if (!xy) return false;
    const double length = static_cast<double>(count - 1) / MOTION_SAMPLE_RATE;
    out = motionSampleAt(xy, count, clamp(u, 0, 1) * length);
    return true;
  }

  MotionFamily motionFamily() const noexcept { return family; }

 private:
  /** The selected slot's motion and its point count, or null when it is empty. */
  const float* motion(int& count) const noexcept {
    if (counts[selected - 1] >= 2) {
      count = counts[selected - 1];
      return slots[selected - 1].data();
    }
    const std::vector<float>& own = builtins[static_cast<int>(builtin)];
    if (selected == BUILTIN_SLOT && own.size() >= 4) {
      count = static_cast<int>(own.size() / 2);
      return own.data();
    }
    count = 0;
    return nullptr;
  }

  MotionFamily family = MotionFamily::Quad;
  std::vector<float> slots[MOTION_SLOTS];
  int counts[MOTION_SLOTS] = {};
  std::vector<float> builtins[MOTION_BUILTINS];  // by MotionBuiltin
  MotionBuiltin builtin = MotionBuiltin::Circle;
  int selected = BUILTIN_SLOT;
  bool playing = false;
  double t = 0;
  double loop = 0;
};

}  // namespace dsp
