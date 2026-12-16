#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "SensorProtocol.h"

namespace ToolcartRx {

struct Frame {
  uint32_t sequence;
  uint8_t sensor;
  Toolcart::Reading reading;
};

enum ParseResult { PARSE_OK, BAD_FORMAT, BAD_CRC };

inline bool unsignedNumber(const char* text, uint32_t& result) {
  if (text == nullptr || *text == '\0') return false;
  uint32_t number = 0;
  for (const char* p = text; *p; ++p) {
    if (*p < '0' || *p > '9') return false;
    const uint32_t digit = static_cast<uint32_t>(*p - '0');
    if (number > (UINT32_MAX - digit) / 10U) return false;
    number = number * 10U + digit;
  }
  result = number;
  return true;
}

inline int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Mutates a complete NUL-terminated line, excluding its LF byte.
inline ParseResult parseFrame(char* line, Frame& output) {
  if (line == nullptr || line[0] != '$') return BAD_FORMAT;
  char* star = strchr(line + 1, '*');
  if (star == nullptr || strlen(star + 1) != 4) return BAD_FORMAT;
  uint16_t expected = 0;
  for (uint8_t i = 1; i <= 4; ++i) {
    const int digit = hexDigit(star[i]);
    if (digit < 0) return BAD_FORMAT;
    expected = static_cast<uint16_t>((expected << 4) | digit);
  }
  if (Toolcart::crc16(line + 1, static_cast<size_t>(star - line - 1)) != expected)
    return BAD_CRC;
  *star = '\0';

  char* fields[5];
  fields[0] = line + 1;
  uint8_t count = 1;
  for (char* p = line + 1; *p; ++p) {
    if (*p == ',') {
      if (count == 5) return BAD_FORMAT;
      *p = '\0';
      fields[count++] = p + 1;
    }
  }
  if (count != 5 || strcmp(fields[0], "US1") != 0) return BAD_FORMAT;
  uint32_t sequence, sensor, status;
  if (!unsignedNumber(fields[1], sequence) || !unsignedNumber(fields[2], sensor)
      || !unsignedNumber(fields[4], status)) return BAD_FORMAT;
  if (sensor < 1 || sensor > Toolcart::SENSOR_COUNT || status > 3) return BAD_FORMAT;

  int32_t distance = -1;
  if (status == 0) {
    uint32_t value;
    if (!unsignedNumber(fields[3], value) || value < 20 || value > 4000) return BAD_FORMAT;
    distance = static_cast<int32_t>(value);
  } else if (strcmp(fields[3], "-1") != 0) {
    return BAD_FORMAT;
  }
  output.sequence = sequence;
  output.sensor = static_cast<uint8_t>(sensor);
  output.reading = {distance, static_cast<Toolcart::Status>(status)};
  return PARSE_OK;
}

struct SensorState {
  bool seen;
  uint32_t receivedMs;
  uint32_t sequence;  // Distinguishes new measurements from repeated main-loop reads.
  Toolcart::Reading reading;
};

struct Statistics {
  uint32_t bytes;
  uint32_t accepted;
  uint32_t badFrames;
  uint32_t crcErrors;
  uint32_t duplicates;
  uint32_t gapEvents;
  uint32_t missingFrames;
  uint32_t resets;
};

class Receiver {
 public:
  // Initial integration setting; validate latency/braking on the actual cart.
  static const uint32_t STALE_MS = 350;
  static const uint32_t LINE_TIMEOUT_MS = 150;

  Receiver() : stats_{}, length_(0), collecting_(false), lineStartedMs_(0),
      haveSequence_(false), lastSequence_(0), haveFrame_(false), lastFrameMs_(0) {
    invalidateSensors();
  }

  void tick(uint32_t now) {
    if (collecting_ && static_cast<uint32_t>(now - lineStartedMs_) > LINE_TIMEOUT_MS) {
      collecting_ = false;
      length_ = 0;
      ++stats_.badFrames;
    }
  }

  bool feed(uint8_t value, uint32_t now) {
    tick(now);
    ++stats_.bytes;
    if (value == '$') {
      if (collecting_) ++stats_.badFrames;
      collecting_ = true;
      lineStartedMs_ = now;
      length_ = 1;
      line_[0] = '$';
      return false;
    }
    if (!collecting_) return false;
    if (value == '\n') {
      line_[length_] = '\0';
      collecting_ = false;
      length_ = 0;
      Frame frame;
      const ParseResult result = parseFrame(line_, frame);
      if (result != PARSE_OK) {
        ++stats_.badFrames;
        if (result == BAD_CRC) ++stats_.crcErrors;
        return false;
      }
      return accept(frame, now);
    }
    if (value < 32 || value > 126 || length_ >= sizeof(line_) - 1) {
      collecting_ = false;
      length_ = 0;
      ++stats_.badFrames;
      return false;
    }
    line_[length_++] = static_cast<char>(value);
    return false;
  }

  const Statistics& stats() const { return stats_; }
  void invalidateReadings() { invalidateSensors(); haveFrame_ = false; }
  void resetStream() {
    collecting_ = false;
    length_ = 0;
    invalidateReadings();
  }
  const SensorState& sensor(uint8_t index) const { return sensors_[index]; }
  bool haveFrame() const { return haveFrame_; }
  bool linkFresh(uint32_t now) const {
    return haveFrame_ && static_cast<uint32_t>(now - lastFrameMs_) <= STALE_MS;
  }
  bool fresh(uint8_t index, uint32_t now) const {
    return index < Toolcart::SENSOR_COUNT && sensors_[index].seen
        && static_cast<uint32_t>(now - sensors_[index].receivedMs) <= STALE_MS;
  }
  bool allCurrentValid(uint32_t now) const {
    for (uint8_t i = 0; i < Toolcart::SENSOR_COUNT; ++i)
      if (!fresh(i, now) || sensors_[i].reading.status != Toolcart::STATUS_OK) return false;
    return true;
  }

 private:
  SensorState sensors_[Toolcart::SENSOR_COUNT];
  Statistics stats_;
  char line_[64];
  size_t length_;
  bool collecting_;
  uint32_t lineStartedMs_;
  bool haveSequence_;
  uint32_t lastSequence_;
  bool haveFrame_;
  uint32_t lastFrameMs_;

  void invalidateSensors() {
    for (uint8_t i = 0; i < Toolcart::SENSOR_COUNT; ++i) {
      sensors_[i].seen = false;
      sensors_[i].receivedMs = 0;
      sensors_[i].sequence = 0;
      sensors_[i].reading = {-1, Toolcart::STATUS_NOT_SAMPLED};
    }
  }

  bool accept(const Frame& frame, uint32_t now) {
    if (haveSequence_) {
      const uint32_t delta = frame.sequence - lastSequence_;
      if (delta == 0) {
        ++stats_.duplicates;
        return false;  // Repeated packets never renew freshness.
      }
      if (delta >= 0x80000000UL) {
        ++stats_.resets;
        invalidateSensors();
      } else if (delta > 1) {
        ++stats_.gapEvents;
        stats_.missingFrames += delta - 1;
        invalidateSensors();
      }
    }
    if (haveFrame_ && !linkFresh(now)) invalidateSensors();

    lastSequence_ = frame.sequence;
    haveSequence_ = true;
    lastFrameMs_ = now;
    haveFrame_ = true;
    ++stats_.accepted;
    SensorState& state = sensors_[frame.sensor - 1];
    state.seen = true;
    state.receivedMs = now;
    state.sequence = frame.sequence;
    state.reading = frame.reading;  // An invalid attempt replaces a valid old distance.
    return true;
  }
};

}  // namespace ToolcartRx
