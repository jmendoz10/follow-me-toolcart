#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

namespace Toolcart {

constexpr uint8_t SENSOR_COUNT = 3;
inline const char* sensorName(uint8_t index) {
  switch (index) {
    case 0: return "FRONT_LEFT";
    case 1: return "FRONT_RIGHT";
    case 2: return "REAR";
    default: return "UNKNOWN";
  }
}

enum Status : uint8_t {
  STATUS_OK = 0,
  STATUS_NO_ECHO = 1,
  STATUS_ECHO_HIGH = 2,
  STATUS_OUTSIDE_WINDOW = 3,
  STATUS_NOT_SAMPLED = 4
};

struct Reading {
  int32_t distanceMm;
  Status status;
};

// A missing pulse is unknown; it never becomes zero cm or "clear".
inline Reading classifyEcho(uint32_t echoUs, bool highBeforeTrigger = false) {
  if (highBeforeTrigger) return {-1, STATUS_ECHO_HIGH};
  if (echoUs == 0) return {-1, STATUS_NO_ECHO};
  const uint32_t mm = static_cast<uint32_t>(
      (static_cast<uint64_t>(echoUs) * 343ULL + 1000ULL) / 2000ULL);
  if (mm < 20 || mm > 4000) return {-1, STATUS_OUTSIDE_WINDOW};
  return {static_cast<int32_t>(mm), STATUS_OK};
}

inline const char* statusText(Status status) {
  switch (status) {
    case STATUS_OK: return "OK";
    case STATUS_NO_ECHO: return "NO_ECHO";
    case STATUS_ECHO_HIGH: return "ECHO_HIGH";
    case STATUS_OUTSIDE_WINDOW: return "OUTSIDE_2_400_CM";
    default: return "NOT_SAMPLED";
  }
}

// CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF,
// no reflection, final XOR 0. "123456789" -> 0x29B1.
inline uint16_t crc16(const char* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(data[i])) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint16_t>((crc & 0x8000U)
          ? (crc << 1) ^ 0x1021U : (crc << 1));
    }
  }
  return crc;
}

// One fresh sensor attempt per frame, including invalid attempts.
// $US1,sequence,sensor_number,distance_mm,status*CCCC\n
// CRC covers only the bytes between '$' and '*'.
inline size_t makeFrame(char* output, size_t capacity, uint32_t sequence,
                        uint8_t sensorNumber, const Reading& reading) {
  if (output == nullptr || capacity == 0) return 0;
  output[0] = '\0';
  if (sensorNumber < 1 || sensorNumber > SENSOR_COUNT || reading.status > STATUS_OUTSIDE_WINDOW) return 0;
  if (reading.status == STATUS_OK) {
    if (reading.distanceMm < 20 || reading.distanceMm > 4000) return 0;
  } else if (reading.distanceMm != -1) {
    return 0;
  }

  char payload[48];
  const int payloadLength = snprintf(payload, sizeof(payload), "US1,%lu,%u,%ld,%u",
      static_cast<unsigned long>(sequence), static_cast<unsigned int>(sensorNumber),
      static_cast<long>(reading.distanceMm), static_cast<unsigned int>(reading.status));
  if (payloadLength <= 0 || static_cast<size_t>(payloadLength) >= sizeof(payload)) return 0;

  const int frameLength = snprintf(output, capacity, "$%s*%04X\n", payload,
      static_cast<unsigned int>(crc16(payload, static_cast<size_t>(payloadLength))));
  if (frameLength <= 0 || static_cast<size_t>(frameLength) >= capacity) {
    output[0] = '\0';
    return 0;
  }
  return static_cast<size_t>(frameLength);
}

}  // namespace Toolcart
