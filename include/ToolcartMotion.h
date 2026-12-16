#pragma once
#include <stdint.h>
#include <cmath>

namespace ToolcartMotion {

struct Stick { uint16_t x, y; };
constexpr Stick CENTER = {508, 524};
constexpr int STOP_MM = 200;
constexpr int SLOW_MM = 500;
constexpr int RELEASE_MM = 250;
constexpr int STEERING_TOLERANCE = 16;  // Includes the captured -9 forward X offset.
constexpr uint8_t SLOW_CONFIRM_SAMPLES = 3;

inline int absolute(int value) { return value < 0 ? -value : value; }
inline int smaller(int a, int b) { return a < b ? a : b; }
inline int clamp(int value, int low, int high) {
  return value < low ? low : (value > high ? high : value);
}

// Same captured endpoints as the working phone/takeover firmware.
inline Stick fromPercent(int x, int y) {
  x = clamp(x, -100, 100);
  y = clamp(y, -100, 100);
  int rawX = 508 + x * (x >= 0 ? 515 : 508) / 100;
  if (y > 0) rawX -= 9 * y * (100 - absolute(x)) / 10000;
  return {static_cast<uint16_t>(clamp(rawX, 0, 1023)),
          static_cast<uint16_t>(524 + y * (y >= 0 ? 499 : 524) / 100)};
}

// Normalize phone direction, retaining angle but discarding drag distance.
// Keep physical joystick normalization separate and unchanged.
inline Stick fromDirection(int x, int y) {
  x = clamp(x,-100,100); y = clamp(y,-100,100);
  const double length = std::sqrt(double(x*x + y*y));
  if (length < 13.0) return CENTER;
  return fromPercent(int(std::lround(x*100.0/length)),
                     int(std::lround(y*100.0/length)));
}

struct Observation {
  bool valid;
  int32_t distanceMm;
};

// Slowdown uses the largest distance from three consecutive close measurements.
// Thus a single short echo cannot introduce a new, stronger speed reduction.
// Stops and their release hysteresis always use the unfiltered observation.
class SlowdownConfirmation {
 public:
  void observe(bool valid, bool noEcho, uint32_t sequence, int32_t distanceMm) {
    if (!valid) { count_ = next_ = 0; haveSequence_ = false; return; }
    if (haveSequence_ && sequence == sequence_) return;
    haveSequence_ = true;
    sequence_ = sequence;
    if (noEcho || distanceMm >= SLOW_MM) { count_ = next_ = 0; return; }
    distances_[next_] = distanceMm;
    next_ = (next_ + 1) % SLOW_CONFIRM_SAMPLES;
    if (count_ < SLOW_CONFIRM_SAMPLES) ++count_;
  }
  int32_t distanceMm() const {
    if (count_ < SLOW_CONFIRM_SAMPLES) return SLOW_MM;
    int32_t result = distances_[0];
    for (uint8_t i = 1; i < SLOW_CONFIRM_SAMPLES; ++i)
      if (distances_[i] > result) result = distances_[i];
    return result;
  }
  uint8_t count() const { return count_; }
 private:
  int32_t distances_[SLOW_CONFIRM_SAMPLES]{};
  uint32_t sequence_ = 0;
  uint8_t count_ = 0, next_ = 0;
  bool haveSequence_ = false;
};

struct Limited {
  Stick stick;
  uint16_t permille;
  bool blocked;
  const char* reason;
};

class ObstacleLimiter {
 public:
  void update(const Observation (&sensors)[3], const int32_t* slowdownDistances = nullptr) {
    frontValid_ = sensors[0].valid && sensors[1].valid;
    rearValid_ = sensors[2].valid;
    // One near front sensor must latch a stop even if the other is unknown.
    if ((sensors[0].valid && sensors[0].distanceMm <= STOP_MM)
        || (sensors[1].valid && sensors[1].distanceMm <= STOP_MM)) frontLatched_ = true;
    if (frontValid_ && sensors[0].distanceMm >= RELEASE_MM
        && sensors[1].distanceMm >= RELEASE_MM) frontLatched_ = false;
    if (rearValid_ && sensors[2].distanceMm <= STOP_MM) rearLatched_ = true;
    if (rearValid_ && sensors[2].distanceMm >= RELEASE_MM) rearLatched_ = false;

    const int32_t left = slowdownDistances ? slowdownDistances[0] : sensors[0].distanceMm;
    const int32_t right = slowdownDistances ? slowdownDistances[1] : sensors[1].distanceMm;
    const int32_t rear = slowdownDistances ? slowdownDistances[2] : sensors[2].distanceMm;
    frontScale_ = frontValid_ && !frontLatched_ ? scale(smaller(left, right)) : 0;
    rearScale_ = rearValid_ && !rearLatched_ ? scale(rear) : 0;
  }

  Limited apply(Stick requested) const {
    const int dx = int(requested.x) - CENTER.x;
    const int dy = int(requested.y) - CENTER.y;
    if (dx == 0 && dy == 0) return {CENTER, 1000, false, "CENTER"};
    uint16_t factor;
    const char* reason;
    if (absolute(dx) > STEERING_TOLERANCE || dy == 0) {
      factor = static_cast<uint16_t>(smaller(frontScale_, rearScale_));
      reason = !frontValid_ || !rearValid_ ? "SENSOR DATA" : "TURN OBSTACLE";
    } else if (dy > 0) {
      factor = frontScale_;
      reason = frontValid_ ? "FRONT OBSTACLE" : "FRONT DATA";
    } else {
      factor = rearScale_;
      reason = rearValid_ ? "REAR OBSTACLE" : "REAR DATA";
    }
    if (factor == 0) return {CENTER, 0, true, reason};
    const Stick limited{
        static_cast<uint16_t>(int(CENTER.x) + dx * factor / 1000),
        static_cast<uint16_t>(int(CENTER.y) + dy * factor / 1000)};
    return {limited, factor, false, factor < 1000 ? "SLOWING" : "CLEAR"};
  }

  uint16_t frontScale() const { return frontScale_; }
  uint16_t rearScale() const { return rearScale_; }

 private:
  bool frontValid_ = false, rearValid_ = false;
  bool frontLatched_ = false, rearLatched_ = false;
  uint16_t frontScale_ = 0, rearScale_ = 0;

  static uint16_t scale(int32_t mm) {
    if (mm <= STOP_MM) return 0;
    if (mm >= SLOW_MM) return 1000;
    return static_cast<uint16_t>((mm - STOP_MM) * 1000 / (SLOW_MM - STOP_MM));
  }
};

}  // namespace ToolcartMotion
