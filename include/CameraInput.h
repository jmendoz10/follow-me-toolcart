#pragma once
#include <stdint.h>
#include <cmath>

// Percent joystick requests, independent of the phone's direction-only mapping.
namespace ToolcartCamera {
constexpr uint32_t QUERY_MS = 100;
constexpr uint32_t RESPONSE_MS = 250;
constexpr uint32_t STALE_MS = 400;
constexpr uint32_t LOSS_GRACE_MS = 250;
constexpr int MAX_FORWARD = 35;
constexpr int MAX_TURN = 15;

struct Tracker {
  bool armed = false;
  bool received = false;
  bool detected = false;
  bool tracking = false;
  bool pending = false;
  uint8_t consecutive = 0;
  uint32_t token = 0, queryAt = 0, sampleAt = 0, seenAt = 0, frame = 0, stepAt = 0;
  int targetX = 0, targetY = 0;
  float x = 0, y = 0;

  void reset(bool enable, uint32_t now) {
    // Invalidate a response issued before a stop or ownership change.
    const uint32_t nextToken = token + 1;
    *this = Tracker{};
    token = nextToken;
    armed = enable;
    queryAt = now - QUERY_MS;
    stepAt = now;
  }
  bool fresh(uint32_t now) const { return received && now - sampleAt < STALE_MS; }
  bool query(uint32_t now) {
    if (now - queryAt < QUERY_MS) return false;
    if (pending && now - queryAt < RESPONSE_MS) return false;
    ++token;
    pending = true;
    queryAt = now;
    return true;
  }
  bool accept(uint32_t replyToken, uint32_t frameId, int found, int sx, int sy, uint32_t now) {
    if (!pending || replyToken != token || now - queryAt >= RESPONSE_MS) return false;
    if (found < 0 || found > 1 || sy < 0 || sy > MAX_FORWARD ||
        sx < -MAX_TURN || sx > MAX_TURN || std::abs(sx) * 4 > sy * 3) return false;
    if (!found && (sx || sy)) return false;
    // A duplicate camera frame cannot refresh the command lease.
    if (received && frameId == frame) return false;
    if (!fresh(now)) { tracking = false; consecutive = 0; }
    pending = false;
    received = true;
    sampleAt = now;
    frame = frameId;
    detected = found != 0;
    if (detected) {
      seenAt = now;
      if (consecutive < 3) ++consecutive;
      if (consecutive >= 3) tracking = true;
      targetX = sx;
      targetY = sy;
    } else {
      consecutive = 0;
    }
    return true;
  }
  static float approach(float value, float target, float step) {
    if (value < target) return std::fmin(target, value + step);
    return std::fmax(target, value - step);
  }
  void tick(uint32_t now) {
    const uint32_t delta = now - stepAt;
    stepAt = now;
    if (!armed || !fresh(now)) {
      x = y = 0;
      tracking = false;
      consecutive = 0;
      return;
    }
    if (!detected && now - seenAt >= LOSS_GRACE_MS) tracking = false;
    const float seconds = (delta > 40 ? 40 : delta) / 1000.0f;
    const float forward = tracking ? targetY : 0;
    y = approach(y, forward, seconds * (forward > y ? 20.0f : 100.0f));
    x = approach(x, tracking ? targetX : 0, seconds * 40.0f);
    const float turnLimit = y * 0.75f;
    x = std::fmax(-turnLimit, std::fmin(turnLimit, x));
  }
};
}
