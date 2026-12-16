#pragma once
#include <stdint.h>
#include <math.h>
#include "ToolcartMotion.h"

namespace ToolcartJoystick {

constexpr int DEADZONE = 180;
constexpr uint32_t CENTER_DWELL_MS = 300;

struct Percent { int x, y; };

inline int axisPercent(int raw, int center, bool invert) {
  int result = 0;
  if (raw > center + DEADZONE) {
    const int span = 4095 - center - DEADZONE;
    if (span > 0) result = (raw - center - DEADZONE) * 100 / span;
  } else if (raw < center - DEADZONE) {
    const int span = center - DEADZONE;
    if (span > 0) result = -(center - DEADZONE - raw) * 100 / span;
  }
  result = ToolcartMotion::clamp(result, -100, 100);
  return invert ? -result : result;
}

inline Percent normalize(int rawX, int rawY, int centerX, int centerY,
                         bool invertX, bool invertY) {
  int x = axisPercent(rawX, centerX, invertX);
  int y = axisPercent(rawY, centerY, invertY);
  const int magnitudeSquared = x*x + y*y;
  if (magnitudeSquared > 10000) {
    const float magnitude = sqrtf(static_cast<float>(magnitudeSquared));
    x = static_cast<int>(x * 100.0f / magnitude);
    y = static_cast<int>(y * 100.0f / magnitude);
  }
  return {x, y};
}

class CenterArm {
 public:
  void reset() { armed_ = false; timing_ = false; }
  void update(bool centered, bool ready, uint32_t now) {
    if (!ready) { reset(); return; }
    if (armed_) return;
    if (!centered) { timing_ = false; return; }
    if (!timing_) { timing_ = true; since_ = now; }
    if (static_cast<uint32_t>(now - since_) >= CENTER_DWELL_MS) armed_ = true;
  }
  bool armed() const { return armed_; }
 private:
  bool armed_ = false, timing_ = false;
  uint32_t since_ = 0;
};

}  // namespace ToolcartJoystick
