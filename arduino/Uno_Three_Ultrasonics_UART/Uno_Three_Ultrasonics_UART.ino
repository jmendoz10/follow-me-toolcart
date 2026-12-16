/*
  Arduino UNO R4 Minima: three ultrasonic sensors with one-way UART output.
  Front-left D2/D3, front-right D4/D5, rear D6/D7 (TRIG/ECHO).
  All sensors: VCC -> Uno 5V, GND -> Uno GND. Sensor wiring stays unchanged.

  USB Serial Monitor: 115200. Serial1 output on D1/TX: 9600 baud, 8N1.
  Uno D1 -> existing shifter HV2; LV2 -> ESP32 GPIO18. Common ground.
  Shifter HV -> upper regulated 5V; LV -> ESP32 3V3. No direct 5V-to-ESP32 wire.
  D0/RX is unused. Follow README for powering the two assemblies.

  Sends one checked packet after each attempt, including invalid readings.
  The built-in L LED shows loop activity only. No motor commands are sent.
*/
#include <Arduino.h>
#include "SensorProtocol.h"

constexpr uint8_t SENSOR_COUNT = Toolcart::SENSOR_COUNT;
constexpr uint8_t TRIG_PINS[SENSOR_COUNT] = {2, 4, 6};
constexpr uint8_t ECHO_PINS[SENSOR_COUNT] = {3, 5, 7};
constexpr uint32_t PING_INTERVAL_US = 65000UL;
constexpr unsigned long ECHO_TIMEOUT_US = 30000UL;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500UL;

Toolcart::Reading readings[SENSOR_COUNT] = {
  {-1, Toolcart::STATUS_NOT_SAMPLED}, {-1, Toolcart::STATUS_NOT_SAMPLED},
  {-1, Toolcart::STATUS_NOT_SAMPLED}
};
uint8_t nextSensor = 0;
uint32_t sequenceNumber = 0;
uint32_t lastPingUs = 0;
uint32_t lastHeartbeatMs = 0;
bool heartbeatOn = false;

void sampleSensor(uint8_t index) {
  if (digitalRead(ECHO_PINS[index]) == HIGH) {
    readings[index] = Toolcart::classifyEcho(0, true);
    return;
  }
  digitalWrite(TRIG_PINS[index], LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PINS[index], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PINS[index], LOW);
  const uint32_t echoUs = static_cast<uint32_t>(
      pulseIn(ECHO_PINS[index], HIGH, ECHO_TIMEOUT_US));
  readings[index] = Toolcart::classifyEcho(echoUs);
}

void transmitSample(uint8_t index) {
  char frame[64];
  const size_t length = Toolcart::makeFrame(frame, sizeof(frame), sequenceNumber,
      static_cast<uint8_t>(index + 1), readings[index]);
  if (length != 0) {
    Serial1.write(reinterpret_cast<const uint8_t*>(frame), length);
  } else if (Serial) {
    Serial.println("FRAME_ENCODING_ERROR");
  }
  ++sequenceNumber;  // Unsigned rollover is intentional.
}

void printScan() {
  if (!Serial) return;
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    if (i != 0) Serial.print(" | ");
    Serial.print(Toolcart::sensorName(i));
    Serial.print(": ");
    if (readings[i].status == Toolcart::STATUS_OK) {
      Serial.print(readings[i].distanceMm / 10.0f, 1);
      Serial.print(" cm");
    } else {
      Serial.print(Toolcart::statusText(readings[i].status));
    }
  }
  Serial.println();
}

void setup() {
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    pinMode(TRIG_PINS[i], OUTPUT);
    digitalWrite(TRIG_PINS[i], LOW);
    pinMode(ECHO_PINS[i], INPUT);
  }
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);
  Serial1.begin(9600);  // Default 8N1; UNO R4 Minima D1/TX.
  const uint32_t startedAt = static_cast<uint32_t>(millis());
  while (!Serial && static_cast<uint32_t>(millis() - startedAt) < 3000UL) delay(10);
  if (Serial) {
    Serial.println("UNO R4: 3 ultrasonic sensors; USB=115200; D1 TX=9600.");
    Serial.println("FRONT_LEFT D2/D3 | FRONT_RIGHT D4/D5 | REAR D6/D7 (TRIG/ECHO)");
    Serial.println("NO_ECHO means unknown distance. L LED indicates loop activity only.");
  }
  delay(100);
  lastPingUs = static_cast<uint32_t>(micros()) - PING_INTERVAL_US;
  lastHeartbeatMs = static_cast<uint32_t>(millis());
}

void loop() {
  const uint32_t nowMs = static_cast<uint32_t>(millis());
  if (static_cast<uint32_t>(nowMs - lastHeartbeatMs) >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = nowMs;
    heartbeatOn = !heartbeatOn;
    digitalWrite(LED_BUILTIN, heartbeatOn ? HIGH : LOW);
  }
  const uint32_t nowUs = static_cast<uint32_t>(micros());
  if (static_cast<uint32_t>(nowUs - lastPingUs) < PING_INTERVAL_US) return;
  lastPingUs = nowUs;

  sampleSensor(nextSensor);
  transmitSample(nextSensor);
  nextSensor = static_cast<uint8_t>((nextSensor + 1) % SENSOR_COUNT);
  if (nextSensor == 0) printScan();
}
