/*
 * Follow Me Toolcart: three ultrasonic sensors and onboard joystick mode.
 * Based on the user's attached working SharkBus/BLE main.cpp.
 * UNO UART: 9600 8N1 -> GPIO18 through the existing HV2/LV2 shifter.
 * Joystick: VRx=34, VRy=35, SW unused, GND=GND, supply=3V3 even if marked +5V.
 * APP / JOY / CAMERA modes. CAMERA accepts bounded, leased Pi tracking commands.
 * Phone joystick uses direction only outside a 13% center dead zone. Speed uses levels 1..5.
 * MODE APP / MODE JOY / MODE CAMERA / MODE, JOY, JOYCAL, SENSORS, SPEED 1..5.
 * 50 cm slowdown, 20 cm command stop, 25 cm obstacle-release hysteresis.
 * Fresh NO_ECHO reports impose no distance limit; stale/faulted data still blocks.
 * Three consecutive close samples confirm slowdown; 20 cm stops remain immediate.
 * Single existing SBH wake relay on GPIO26. SBL uses the existing fixed bias.
 * GPIO32 is never configured or driven. Original source retained in reference/.
 * Begin validation with the unoccupied base secured and drive wheels raised.
 * These thresholds command motion limits; actual stopping distance is unverified.
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLESecurity.h>
#include <esp_gap_ble_api.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <string>
#include "SensorReceiver.h"
#include "ToolcartMotion.h"
#include "JoystickInput.h"
#include "CameraInput.h"
#include <cerrno>
#include <climits>

namespace {
// Runtime state is owned by the main loop. Reboot restores the build default.
#ifndef TOOLCART_ENABLE_SENSOR_LIMITS
#define TOOLCART_ENABLE_SENSOR_LIMITS 1
#endif
bool sensorLimitsEnabled = TOOLCART_ENABLE_SENSOR_LIMITS != 0;

constexpr uint8_t kRx = 16;
constexpr uint8_t kTx = 17;
constexpr uint8_t kDriverEnable = 25;
constexpr uint8_t kWakeRelay = 26;
constexpr uint8_t kReceiverDisable = 27;
constexpr uint8_t kSensorRx = 18, kSensorUnusedTx = 19;
constexpr uint8_t kJoystickX = 34, kJoystickY = 35;
constexpr bool kInvertJoystickX = false;
constexpr bool kInvertJoystickY = true;  // Verify with JOY before enabling drive.
constexpr uint32_t kJoystickSampleMs = 20;
constexpr uint32_t kSensorServiceStallMs = 100;

constexpr uint32_t kPulseMs = 300;
constexpr uint32_t kRelayReleaseMs = 20;
constexpr uint32_t kPollMs = 20;
constexpr uint32_t kStartupTimeoutMs = 1000;
constexpr uint32_t kStatusTimeoutMs = 75;
constexpr uint32_t kPowerDownTimeoutMs = 1000;
constexpr uint32_t kHornPressMs = 200;
constexpr uint32_t kDiagnosticTimeoutMs = 700;
constexpr uint32_t kAxisTransitionMs = 240;
constexpr uint16_t kCenter = 512;
constexpr uint16_t kBenchSpeedAxis = kCenter + 32;
constexpr uint8_t kMaxStepPolls = 3;
constexpr uint8_t kWheelPolls = 40;  // 800 ms at the normal poll rate
constexpr uint32_t kHoldMs = 500;
enum class Input { Usb, Phone, Joystick, Camera };
ToolcartCamera::Tracker camera;
void serviceCamera();
void receiveCamera(const char* command);
enum class DriveMode { App, Joystick, Camera };
const char* modeName(DriveMode mode) {
  return mode == DriveMode::App ? "APP" : (mode == DriveMode::Joystick ? "JOY" : "CAMERA");
}
DriveMode driveMode = DriveMode::App;
bool appNeedsRelease = false;
uint32_t modeChangedAt = 0;
ToolcartJoystick::CenterArm joystickArm;
bool joystickCalibrated = false;
int joystickCenterX = 2048, joystickCenterY = 2048;
int joystickRawX = 2048, joystickRawY = 2048;
uint32_t lastJoystickSample = 0;

void setDriveMode(DriveMode mode);
void toggleDriveMode();
void checkObstacleStop();
void reportSensors();
void reportJoystick();
bool calibrateJoystick();
void serviceJoystick();
void serviceSensors();
void updateObstacleLimits();
void clearPendingPhoneMotion();
uint32_t pairingPasskey = 0;
enum class StopHold { None, Centered, Inhibited };
StopHold stopHold = StopHold::None;  // Only a new release may clear a stopped direction.
bool shutdownPending = false;
bool offUnconfirmed = false;

using Stick = ToolcartMotion::Stick;
constexpr Stick kTakeoverCenter = {508, 524};
bool panelConnected = false;
bool panelModeReports = false;
bool panelProtectionReports = false;
uint8_t panelSpeed = 1;
bool panelHorn = false;
uint32_t hornInputAt = 0;
struct WheelCommand {
  const char* name;
  Stick stick;

  bool centerOnly() const { return stick.x == kTakeoverCenter.x && stick.y == kTakeoverCenter.y; }
};
// X/Y pairs from the working takeover sketch, including its small forward X offset.
constexpr WheelCommand kWheelCommands[] = {
    {"CENTERTEST", kTakeoverCenter},
    {"FWD", {499, 1023}}, {"REV", {508, 0}},
    {"LEFT", {0, 524}}, {"RIGHT", {1023, 524}},
};
WheelCommand panelStick = {"JOYSTICK", kTakeoverCenter};
WheelCommand cameraStick = {"FOLLOWING", kTakeoverCenter};
WheelCommand localStick = {"ONBOARD JOY", kTakeoverCenter};

constexpr uint8_t kEndOfBurst = 0x0F;
constexpr uint8_t kDriveInhibited = 0x40;
constexpr uint8_t kPowerDownNow = 0x10;
constexpr uint8_t kSystemState = 0x0F;
constexpr uint8_t kSystemDriving = 0x20;

// Type 4 from the original remote capture, starting at the packet header.
constexpr uint8_t kStartup[] = {0x74, 0x81, 0x85, 0x8B, 0x80, 0x86,
                                0xA2, 0xA5, 0x80, 0xAD, kEndOfBurst};

enum class Stage {
  Idle, PulseOnly, WakeForBoot, RelayRelease, Startup,
  Neutral, PowerPress, PowerRelease, PowerConfirm, Fault
};

HardwareSerial bus(2);
ToolcartRx::Receiver sensorReceiver;
ToolcartMotion::ObstacleLimiter obstacleLimiter;
ToolcartMotion::Limited sensorMotionLimit(Stick requested) {
  if (!sensorLimitsEnabled) return {requested, 1000, false, "SENSOR BYPASS"};
  return obstacleLimiter.apply(requested);
}

ToolcartMotion::SlowdownConfirmation slowdownConfirmation[3];
uint32_t lastSensorService = 0;
bool sensorDrainPending = false;
uint32_t sensorBacklogResets = 0;
uint16_t appliedScale = 1000;
Stage stage = Stage::Idle;
uint32_t stageStarted = 0;
uint32_t lastTx = 0;
uint32_t lastStatus = 0;
uint8_t powerPressFrames = 0;
uint8_t powerDownReplies = 0;
uint8_t confirmFrames = 0;
uint8_t missingInhibit = 0;
bool inhibitReplyOutstanding = false;
enum class CenterCheck { NeedFrame, Sent, Answered };
CenterCheck centerCheck = CenterCheck::NeedFrame;
int lastPrintedStatus = -1;
uint32_t startupTxCount = 0;

enum class Diagnostic { None, PingQueued, PingSent, HornCentering, HornQueued, HornPressed, HornReleased };
Diagnostic diagnostic = Diagnostic::None;
uint32_t diagnosticStarted = 0;
uint32_t hornPressedAt = 0;
bool lastHornStatus = false;
bool lastWheelBlocked = true;
bool sawHornOn = false;

enum class AxisPhase { Idle, Ready, Step, Restore };
struct AxisTrial {
  AxisPhase phase = AxisPhase::Idle;
  const WheelCommand* wheel = nullptr;
  const char* endReason = "poll limit reached";
  bool powered = false;
  bool sent = false;
  bool replied = false;
  bool requestedInhibit = false;
  bool shutdownAfter = false;
  bool sawStepReply = false;
  uint32_t frames = 0;
  uint32_t stepReplies = 0;
  uint32_t since = 0;
  bool manual = false;
  Input owner = Input::Usb;
  uint32_t lastInput = 0;
};
AxisTrial axis;
bool liveTrialUsed = false;

void setAxisPhase(AxisPhase phase) {
  axis.phase = phase;
  axis.since = millis();
  axis.sent = false;
  axis.replied = false;
}

bool elapsed(uint32_t now, uint32_t since, uint32_t interval) {
  return now - since >= interval;
}

uint8_t stepLimit() {
  return axis.wheel ? kWheelPolls : kMaxStepPolls;
}

void restoreAxis(const char* reason, StopHold hold = StopHold::None) {
  if (axis.owner == Input::Camera && hold != StopHold::None) camera.reset(false, millis());
  if (axis.owner == Input::Joystick) joystickArm.reset();
  if (axis.wheel && (hold == StopHold::Inhibited || stopHold == StopHold::None)) stopHold = hold;
  if (axis.phase != AxisPhase::Restore) {
    axis.endReason = reason;
    setAxisPhase(AxisPhase::Restore);
  }
}

void stopManualInput(const char* reason) {
  if (axis.manual) {
    restoreAxis(reason, StopHold::Inhibited);
  }
}

uint8_t checksum(const uint8_t* data, size_t size) {
  unsigned sum = 0;
  for (size_t i = 0; i < size; ++i) {
    sum += data[i];
  }
  return 0x80 | (0x7F - (sum & 0x7F));
}

struct Reply {
  bool powerUp = false;
  bool otherRemote = false;
  bool hasStatus = false;
  bool driving = false;
  bool soundHorn = false;
  uint8_t status = 0;
  uint8_t data[8]{};  // Type 1 data bytes as received, including their high bits
  uint8_t dataSize = 0;
};

struct Restriction {
  uint8_t index;
  uint8_t mask;
  const char* name;
};
constexpr Restriction kTemporaryDrive = {2, 0x20, "temporary_drive_modification"};
constexpr Restriction kHardRestrictions[] = {
    {0, 0x40, "locked"},
    {2, 0x08, "sleep_requested"}, {2, 0x04, "joystick_calibration"},
    {3, 0x40, "attendant_in_control"}, {5, 0x10, "requested_mode_invalid"},
    {5, 0x0F, "non_drive_operating_mode"},
};

bool present(const Reply& reply, const Restriction& flag) {
  return flag.index < reply.dataSize && (reply.data[flag.index] & flag.mask) != 0;
}

bool hardRestriction(const Reply& reply) {
  for (const auto& flag : kHardRestrictions) {
    if (present(reply, flag)) return true;
  }
  return false;
}

bool blocksWheel(const Reply& reply) {
  return present(reply, kTemporaryDrive) || hardRestriction(reply);
}

Reply latestType1;
Reply stopType1;  // First restriction that caused this trial to return to neutral.

void printType1(const char* label, const Reply& reply) {
  if (!reply.hasStatus) return;
  Serial.printf("%s Type1 wire_data[%u]=", label, static_cast<unsigned>(reply.dataSize));
  for (uint8_t i = 0; i < reply.dataSize; ++i) {
    Serial.printf("%s%02X", i ? " " : "", static_cast<unsigned>(reply.data[i]));
  }
  Serial.printf(" drive_inhibited=%d flags=", (reply.status & kDriveInhibited) != 0);
  bool any = false;
  for (const auto& flag : kHardRestrictions) {
    if (present(reply, flag)) {
      Serial.printf("%s%s", any ? "," : "", flag.name);
      any = true;
    }
  }
  if (present(reply, kTemporaryDrive)) {
    Serial.printf("%s%s", any ? "," : "", kTemporaryDrive.name);
    any = true;
  }
  Serial.println(any ? "" : "none");
}

class ReplyReader {
 public:
  void reset() {
    used_ = 0;
    receiving_ = false;
    pending_ = Reply{};
  }

  void clearCounters() {
    checksumErrors = 0;
    partialPackets = 0;
  }

  bool receiving() const { return receiving_; }

  // A complete, checksum-valid packet also counts when 0F is missing and
  // the bus has been idle for 3 ms, as specified in the SharkBus draft.
  bool finishOnIdle(uint32_t now, Reply& reply) {
    if (!receiving_ || !elapsed(now, lastByte_, 3)) {
      return false;
    }
    discardPartial();
    return finish(reply);
  }

  bool push(uint8_t byte, uint32_t now, Reply& reply) {
    if (elapsed(now, lastByte_, 3)) {
      discardPartial();
    }
    lastByte_ = now;
    receiving_ = true;

    if (byte == kEndOfBurst) {
      discardPartial();
      return finish(reply);
    }

    if ((byte & 0x80) == 0) {
      // Each header starts a fresh packet. A malformed packet must not
      // invalidate a later, independently checksum-valid packet.
      discardPartial();
      packet_[0] = byte;
      used_ = 1;
      size_ = 3 + (byte >> 4);
      return false;
    }
    if (used_ == 0) {
      return false;
    }

    packet_[used_++] = byte;
    if (used_ != size_) {
      return false;
    }
    used_ = 0;
    if (checksum(packet_, size_ - 1) != byte) {
      ++checksumErrors;
      return false;
    }

    const uint8_t type = packet_[0] & 0x0F;
    if (type == 0 && size_ >= 8) {
      pending_.otherRemote = true;
    } else if (type == 5) {
      pending_.powerUp = true;
    } else if (type == 1 && size_ >= 5) {
      // This controller sends three Type 1 data bytes in the saved captures.
      pending_.hasStatus = true;
      pending_.status = packet_[2] & 0x7F;
      pending_.soundHorn = (packet_[3] & 0x01) != 0;  // Type 1 data byte 2
      pending_.driving = size_ >= 6 && (packet_[4] & kSystemDriving) != 0;
      pending_.dataSize = size_ - 2;  // Header and checksum are outside the data.
      std::memcpy(pending_.data, packet_ + 1, pending_.dataSize);
    }
    return false;
  }

  uint32_t checksumErrors = 0;
  uint32_t partialPackets = 0;

 private:
  void discardPartial() {
    if (used_ != 0) {
      ++partialPackets;
      used_ = 0;
    }
  }

  bool finish(Reply& reply) {
    const bool valid = pending_.powerUp || pending_.hasStatus || pending_.otherRemote;
    reply = pending_;
    reset();
    return valid;
  }

  uint8_t packet_[10]{};
  uint8_t used_ = 0;
  uint8_t size_ = 0;
  bool receiving_ = false;
  uint32_t lastByte_ = 0;
  Reply pending_;
};

ReplyReader reader;
uint32_t startupRxCount = 0;
uint8_t startupRxSample[128]{};
size_t startupRxSaved = 0;

void printStartupRx() {
  Serial.printf("Startup RX bytes=%lu checksum_errors=%lu partial_packets=%lu\n",
                static_cast<unsigned long>(startupRxCount),
                static_cast<unsigned long>(reader.checksumErrors),
                static_cast<unsigned long>(reader.partialPackets));
  if (startupRxSaved == 0) {
    Serial.println("No UART bytes reached RX2 during the startup window.");
    return;
  }
  Serial.println("Startup RX first bytes (hex)");
  for (size_t i = 0; i < startupRxSaved; ++i) {
    Serial.printf("%02X ", static_cast<unsigned>(startupRxSample[i]));
    if ((i + 1) % 16 == 0) {
      Serial.println();
    }
  }
  if (startupRxSaved % 16 != 0) {
    Serial.println();
  }
}

void cancelDiagnostic() {
  if (diagnostic != Diagnostic::None) {
    diagnostic = Diagnostic::None;
    Serial.println("Test canceled.");
  }
}

void stopOutput(Stage next, const char* message) {
  camera.reset(false, millis());
  joystickArm.reset();
  panelHorn = false;
  digitalWrite(kWakeRelay, LOW);
  digitalWrite(kDriverEnable, LOW);
  digitalWrite(kReceiverDisable, HIGH);
  reader.reset();
  axis = AxisTrial{};
  centerCheck = CenterCheck::NeedFrame;
  inhibitReplyOutstanding = false;
  shutdownPending = false;
  stage = next;
  cancelDiagnostic();
  Serial.println(message);
}

void sendBurst(const uint8_t* bytes, size_t size) {
  digitalWrite(kReceiverDisable, HIGH);
  digitalWrite(kDriverEnable, HIGH);
  delayMicroseconds(20);
  bus.write(bytes, size);
  bus.flush(true);
  digitalWrite(kDriverEnable, LOW);
  digitalWrite(kReceiverDisable, LOW);
}

void buildType0(Stick stick, uint8_t pot, uint8_t buttons, uint8_t control, uint8_t (&frame)[10]) {
  frame[0] = 0x60;
  frame[1] = 0x80 | (stick.y >> 3);
  frame[2] = 0x80 | (stick.x >> 3);
  frame[3] = 0x80 | (pot >> 1);
  frame[4] = 0x80 | ((pot & 1) << 6) | ((stick.y & 7) << 3) | (stick.x & 7);
  frame[5] = buttons;
  frame[6] = control;
  frame[7] = 0x80;
  frame[8] = checksum(frame, 8);
  frame[9] = kEndOfBurst;
}

bool hornTestActive() {
  return diagnostic == Diagnostic::HornCentering || diagnostic == Diagnostic::HornQueued ||
         diagnostic == Diagnostic::HornPressed || diagnostic == Diagnostic::HornReleased;
}

bool sendControl(bool powerPressed = false, bool powerDownConfirmed = false,
                 bool hornPressed = false) {
  // The shutdown exchange and bench diagnostics use their original inhibited frames.
  Stick stick = {kCenter, kCenter};
  uint8_t pot = 255;
  bool inhibit = true;
  const bool wheelSession = stage == Stage::Neutral && !shutdownPending && !axis.shutdownAfter &&
      !offUnconfirmed && !hornTestActive() && (axis.phase == AxisPhase::Idle || axis.wheel);
  if (wheelSession) {
    inhibit = stopHold == StopHold::Inhibited || hardRestriction(latestType1) ||
              (latestType1.status & (kPowerDownNow | kSystemState));
    // A temporary modification requests a stop. Keep sending the captured center
    // while waiting for it to clear. A hard restriction also requests inhibit.
    const bool allowDirection = !inhibit && stopHold == StopHold::None &&
        !present(latestType1, kTemporaryDrive) && !(latestType1.status & kDriveInhibited);
    stick = (allowDirection && axis.phase == AxisPhase::Step) ? axis.wheel->stick : kTakeoverCenter;
    // All ordinary motion sources share the selected speed, including USB trials.
    pot = static_cast<uint8_t>(51 * panelSpeed);
  } else if (!axis.wheel && (axis.phase == AxisPhase::Ready || axis.phase == AxisPhase::Step)) {
    pot = 0;
    inhibit = !axis.powered;
    if (axis.phase == AxisPhase::Step) stick.y = kBenchSpeedAxis;
  }

  // Final check at the motor-frame boundary; every drive-enabled wheel command
  // passes here, regardless of phone, USB or local joystick ownership.
  appliedScale = 1000;
  if (!inhibit && axis.phase == AxisPhase::Step) {
    if (!axis.wheel) {
      restoreAxis("raw powered bench trial disabled", StopHold::Inhibited);
      inhibit = true;
      stick = kTakeoverCenter;
    } else {
      updateObstacleLimits();
      const ToolcartMotion::Limited limit = sensorMotionLimit(stick);
      appliedScale = limit.permille;
      stick = limit.stick;
      if (limit.blocked) {
        restoreAxis(limit.reason, StopHold::Inhibited);
        inhibit = true;
      }
    }
  }

  if (driveMode == DriveMode::Camera) {
    pot = 51;  // Initial camera integration always uses speed level 1.
    if (!camera.armed || !camera.fresh(millis()) ||
        (axis.phase == AxisPhase::Step && axis.owner != Input::Camera)) {
      stick = kTakeoverCenter;
      inhibit = true;
    }
  }

  uint8_t buttons = 0x80;
  if (powerPressed) buttons |= 0x04;
  if (hornPressed || (wheelSession && panelHorn && !elapsed(millis(), hornInputAt, kHoldMs))) buttons |= 0x02;
  uint8_t control = inhibit ? 0x8C : 0x84;
  if (powerDownConfirmed) control |= 0x01;
  uint8_t frame[10];
  buildType0(stick, pot, buttons, control, frame);
  sendBurst(frame, sizeof(frame));
  inhibitReplyOutstanding = inhibit;
  if (!inhibit) missingInhibit = 0;
  if (wheelSession && axis.phase == AxisPhase::Idle && !inhibit) {
    if (centerCheck == CenterCheck::NeedFrame) centerCheck = CenterCheck::Sent;
  } else {
    centerCheck = CenterCheck::NeedFrame;
  }
  return inhibit;
}

void sendAxisPoll(uint32_t now) {
  if (axis.phase == AxisPhase::Step) {
    if ((axis.sent && !axis.replied) || elapsed(now, lastStatus, 2 * kPollMs)) {
      restoreAxis("missed status reply", StopHold::Inhibited);
    } else if (!axis.manual && axis.frames >= stepLimit()) {
      restoreAxis("poll limit reached");
    }
  }
  axis.requestedInhibit = sendControl();
  axis.sent = true;
  axis.replied = false;
  if (axis.phase == AxisPhase::Step) {
    ++axis.frames;
  }
}

void beginPowerPress() {
  offUnconfirmed = false;
  powerPressFrames = 3;
  powerDownReplies = 0;
  stage = Stage::PowerPress;
}

void handleAxisReply(const Reply& reply, bool inhibited, bool powerDown) {
  const bool centerOnly = axis.wheel && axis.wheel->centerOnly();
  // Only associate a reply with a phase after its first frame went out.
  if (powerDown && axis.phase != AxisPhase::Restore) {
    restoreAxis("power-down requested", StopHold::Inhibited);
  } else if (axis.wheel && axis.phase != AxisPhase::Restore && blocksWheel(reply)) {
    stopType1 = reply;
    const bool temporaryOnly = !inhibited && present(reply, kTemporaryDrive) && !hardRestriction(reply);
    restoreAxis(temporaryOnly ? "temporary drive modification requested" : "controller reported a drive restriction",
                temporaryOnly ? StopHold::Centered : StopHold::Inhibited);
  }
  if (reply.driving && (centerOnly || !axis.powered || (axis.phase == AxisPhase::Ready && !axis.wheel) ||
                        (axis.phase == AxisPhase::Step && !axis.sent))) {
    stopOutput(Stage::Fault, "Unexpected driving indication. Use the bench disconnect.");
    return;
  }
  if (axis.phase == AxisPhase::Step && inhibited != !axis.powered) {
    stopType1 = reply;
    restoreAxis("controller changed drive inhibit", StopHold::Inhibited);
    return;
  }
  if (!axis.sent) {
    return;
  }
  if (axis.phase == AxisPhase::Step && !axis.replied) ++axis.stepReplies;
  axis.replied = true;
  if (axis.phase == AxisPhase::Ready && !reply.driving && inhibited == !axis.powered) {
    setAxisPhase(AxisPhase::Step);
  } else if (axis.phase == AxisPhase::Step) {
    axis.sawStepReply = true;
  } else if (axis.phase == AxisPhase::Restore && !reply.driving &&
             (inhibited || (!axis.requestedInhibit && !axis.shutdownAfter && !powerDown))) {
    if (axis.wheel) {
      Serial.printf("%s ended (%s). %s polls=%u, polls with status=%u. Center sent, Type 1 received, drive_inhibited=%d.\n",
                    axis.wheel->name, axis.endReason, centerOnly ? "Centered" : "Motion", static_cast<unsigned>(axis.frames),
                    static_cast<unsigned>(axis.stepReplies), inhibited);
      printType1("BLOCK", stopType1);
      if (centerOnly) printType1("END", reply);
    } else {
      Serial.printf("Axis test: step_frames=%u step_status=%d. Neutral sent; controller reports drive_inhibited=1.\n",
                    static_cast<unsigned>(axis.frames), axis.sawStepReply);
    }
    const bool shutdown = axis.shutdownAfter;
    axis = AxisTrial{};
    missingInhibit = 0;
    if (shutdown) {
      beginPowerPress();
    }
  }
}

void sendDiagnosticPoll(uint32_t now) {
  if (diagnostic == Diagnostic::PingQueued) {
    diagnostic = Diagnostic::PingSent;
  } else if (diagnostic == Diagnostic::HornQueued) {
    diagnostic = Diagnostic::HornPressed;
    hornPressedAt = now;
  } else if (diagnostic == Diagnostic::HornPressed && elapsed(now, hornPressedAt, kHornPressMs)) {
    diagnostic = Diagnostic::HornReleased;
  }
  sendControl(false, false, diagnostic == Diagnostic::HornPressed);
}

void reportDiagnostic(const Reply& reply) {
  if (diagnostic == Diagnostic::PingSent) {
    Serial.printf("PING OK: fresh Type 1 from controller. state=%u drive_inhibited=%d power_down=%d\n",
                  static_cast<unsigned>(reply.status & kSystemState),
                  (reply.status & kDriveInhibited) != 0, (reply.status & kPowerDownNow) != 0);
    diagnostic = Diagnostic::None;
  } else if (diagnostic == Diagnostic::HornCentering && (reply.status & kDriveInhibited)) {
    if (reply.soundHorn) cancelDiagnostic();
    else diagnostic = Diagnostic::HornQueued;
  } else if (diagnostic == Diagnostic::HornQueued && reply.soundHorn) {
    Serial.println("Horn already active before test press.");
    cancelDiagnostic();
  } else if (diagnostic == Diagnostic::HornPressed && reply.soundHorn) {
    sawHornOn = true;
  } else if (diagnostic == Diagnostic::HornReleased && sawHornOn && !reply.soundHorn) {
    Serial.println("HORNTEST OK: controller reported horn on, then off.");
    diagnostic = Diagnostic::None;
  }
}

void startPulse(Stage next) {
  joystickArm.reset();
  panelHorn = false;
  panelSpeed = 1;
  digitalWrite(kDriverEnable, LOW);
  digitalWrite(kReceiverDisable, HIGH);
  reader.reset();
  reader.clearCounters();
  startupRxCount = 0;
  startupRxSaved = 0;
  liveTrialUsed = false;
  stopHold = StopHold::None;
  shutdownPending = false;
  offUnconfirmed = false;
  centerCheck = CenterCheck::NeedFrame;
  inhibitReplyOutstanding = false;
  missingInhibit = 0;
  latestType1 = Reply{};
  stopType1 = Reply{};
  digitalWrite(kWakeRelay, HIGH);
  stageStarted = millis();
  stage = next;
}

void handleReply(const Reply& reply, uint32_t now) {
  if (reply.otherRemote) {
    stopOutput(Stage::Fault, "Another remote sent Type 0. ESP32 transmitter released.");
    return;
  }
  if (stage == Stage::Startup) {
    if (startupTxCount > 0 && reply.powerUp) {
      stage = Stage::Neutral;
      lastStatus = now;
      lastPrintedStatus = -1;
      missingInhibit = 0;
      powerDownReplies = 0;
      Serial.println("Type 5 valid. Starting original takeover neutral at 20 ms per poll.");
    }
    return;
  }
  if (!reply.hasStatus) {
    return;
  }

  lastStatus = now;
  lastHornStatus = reply.soundHorn;
  latestType1 = reply;
  lastWheelBlocked = blocksWheel(reply) || reply.driving;
  const bool inhibited = (reply.status & kDriveInhibited) != 0;
  const bool powerDown = (reply.status & kPowerDownNow) != 0;
  const unsigned systemState = reply.status & kSystemState;
  if (reply.status != lastPrintedStatus) {
    Serial.printf("Type 1 state=%u drive_inhibited=%d power_down=%d\n",
                  systemState, inhibited, powerDown);
    lastPrintedStatus = reply.status;
  }

  // Count at most one missing inhibit acknowledgement per transmitted inhibited poll.
  if (inhibitReplyOutstanding) {
    missingInhibit = inhibited ? 0 : missingInhibit + 1;
    inhibitReplyOutstanding = false;
  }
  if (axis.phase != AxisPhase::Idle) {
    if (systemState != 0) {
      stopOutput(Stage::Fault, "Controller fault during axis trial. Use the bench disconnect.");
    } else {
      handleAxisReply(reply, inhibited, powerDown);
    }
    return;
  }
  if (systemState != 0 || reply.driving || missingInhibit >= 3) {
    stopOutput(Stage::Fault, "Unexpected Type 1 status. Use the bench disconnect.");
    return;
  }

  if (stage == Stage::Neutral) {
    if (powerDown || inhibited || lastWheelBlocked) {
      centerCheck = CenterCheck::NeedFrame;
    } else if (centerCheck == CenterCheck::Sent) {
      centerCheck = CenterCheck::Answered;
    }
    if (powerDown || (hornTestActive() && diagnostic != Diagnostic::HornCentering && !inhibited)) {
      cancelDiagnostic();
    } else {
      reportDiagnostic(reply);
    }
  }

  if (stage == Stage::Neutral || stage == Stage::PowerRelease) {
    powerDownReplies = powerDown ? powerDownReplies + 1 : 0;
    if (powerDownReplies >= 2) {
      stage = Stage::PowerConfirm;
      confirmFrames = 6;
      Serial.println("Power Down Now received. Sending shutdown confirmation.");
    } else if (stage == Stage::Neutral && shutdownPending && inhibited && !powerDown) {
      shutdownPending = false;
      beginPowerPress();
    }
  }
}

void readBus() {
  // Bounded work lets the timing and abort checks run even if the bus is noisy.
  for (int remaining = 64; remaining > 0 && bus.available(); --remaining) {
    const int byte = bus.read();
    if (byte < 0) {
      break;
    }
    Reply reply;
    const uint32_t now = millis();
    if (stage == Stage::Startup) {
      ++startupRxCount;
      if (startupRxSaved < sizeof(startupRxSample)) {
        startupRxSample[startupRxSaved++] = static_cast<uint8_t>(byte);
      }
    }
    if (reader.push(static_cast<uint8_t>(byte), now, reply)) {
      handleReply(reply, now);
      if (stage == Stage::Fault) {
        break;
      }
    }
  }
  Reply reply;
  if (stage != Stage::Fault && !bus.available() && reader.finishOnIdle(millis(), reply)) {
    handleReply(reply, millis());
  }
}

void serviceBus() {
  const uint32_t now = millis();
  if (stage == Stage::Idle || stage == Stage::Fault) {
    return;
  }
  if (stage == Stage::PulseOnly || stage == Stage::WakeForBoot) {
    if (elapsed(now, stageStarted, kPulseMs)) {
      digitalWrite(kWakeRelay, LOW);
      if (stage == Stage::PulseOnly) {
        stopOutput(Stage::Idle, "Pulse complete. Check both scope channels.");
      } else {
        stage = Stage::RelayRelease;
        stageStarted = now;
      }
    }
    return;
  }
  if (stage == Stage::RelayRelease) {
    if (elapsed(now, stageStarted, kRelayReleaseMs)) {
      bus.flush(false);
      digitalWrite(kReceiverDisable, LOW);
      stage = Stage::Startup;
      stageStarted = now;
      lastTx = now - kPollMs;
      startupTxCount = 0;
    }
    return;
  }

  // A reply buffered during a stalled main loop must not restart a movement.
  if (axis.wheel && (axis.phase == AxisPhase::Ready || axis.phase == AxisPhase::Step) &&
      elapsed(now, lastTx, 2 * kPollMs)) {
    restoreAxis("poll interval expired", StopHold::Inhibited);
  }
  readBus();
  if (stage == Stage::Fault) {
    return;
  }
  const uint32_t afterRx = millis();
  if (axis.phase == AxisPhase::Ready && elapsed(afterRx, axis.since, kAxisTransitionMs)) {
    Serial.println("Controller readiness unconfirmed. Returning to inhibited neutral.");
    restoreAxis("readiness timeout", StopHold::Inhibited);
  } else if (axis.manual && (axis.phase == AxisPhase::Ready || axis.phase == AxisPhase::Step) &&
             elapsed(afterRx, axis.lastInput, kHoldMs)) {
    stopManualInput("control input expired");
  } else if (!axis.manual && axis.phase == AxisPhase::Step &&
             elapsed(afterRx, axis.since, (stepLimit() + 1) * kPollMs)) {
    restoreAxis(axis.frames == stepLimit() && axis.replied ? "poll limit reached" : "step deadline reached");
  } else if (axis.phase == AxisPhase::Restore && elapsed(afterRx, axis.since, kAxisTransitionMs)) {
    stopOutput(Stage::Fault, "Centered stop unconfirmed. Use the bench disconnect.");
    return;
  }
  if (diagnostic != Diagnostic::None && elapsed(afterRx, diagnosticStarted, kDiagnosticTimeoutMs)) {
    Serial.println("Test inconclusive: expected controller response was not observed.");
    diagnostic = Diagnostic::None;
  }
  if (stage == Stage::Startup && elapsed(afterRx, stageStarted, kStartupTimeoutMs)) {
    stopOutput(Stage::Fault, "No valid Type 5. Check SBH and the serial turn-around.");
    Serial.printf("Startup Type 4 transmissions=%lu\n", static_cast<unsigned long>(startupTxCount));
    printStartupRx();
    return;
  }
  if (stage != Stage::Startup && stage != Stage::PowerConfirm &&
      elapsed(afterRx, lastStatus, kStatusTimeoutMs)) {
    stopOutput(Stage::Fault, "Type 1 replies stopped. Use the bench disconnect.");
    return;
  }
  if (stage == Stage::PowerRelease && elapsed(afterRx, stageStarted, kPowerDownTimeoutMs)) {
    stage = Stage::Neutral;
    offUnconfirmed = true;
    powerDownReplies = 0;
    Serial.println("Power Down Now timed out. Neutral hold is still active.");
  }
  if (!elapsed(afterRx, lastTx, kPollMs)) {
    return;
  }
  if (reader.receiving() || bus.available()) {
    return;
  }

  lastTx = afterRx;
  if (stage == Stage::Startup) {
    sendBurst(kStartup, sizeof(kStartup));
    ++startupTxCount;
  } else if (stage == Stage::PowerPress && powerPressFrames > 0) {
    sendControl(true);
    --powerPressFrames;
  } else if (stage == Stage::PowerConfirm) {
    sendControl(false, true);
    if (--confirmFrames == 0) {
      stopOutput(Stage::Idle, "Shutdown confirmation sent. Verify controller power-off.");
    }
  } else {
    if (stage == Stage::PowerPress) {
      stage = Stage::PowerRelease;
      stageStarted = afterRx;
    }
    if (axis.phase != AxisPhase::Idle) {
      sendAxisPoll(afterRx);
    } else if (stage == Stage::Neutral) {
      sendDiagnosticPoll(afterRx);
    } else {
      sendControl();
    }
  }
}

bool neutralReady() {
  return stage == Stage::Neutral && centerCheck == CenterCheck::Answered &&
         latestType1.hasStatus && !shutdownPending && !offUnconfirmed &&
         diagnostic == Diagnostic::None && axis.phase == AxisPhase::Idle && !lastWheelBlocked &&
         !elapsed(millis(), lastStatus, 2 * kPollMs) && !elapsed(millis(), lastTx, 2 * kPollMs) &&
         (latestType1.status & (kSystemState | kDriveInhibited | kPowerDownNow)) == 0;
}

bool startWheel(const WheelCommand& wheel, bool held, Input owner, uint32_t at) {
  if ((owner == Input::Camera) != (driveMode == DriveMode::Camera)) return false;
  if (owner == Input::Camera && (!camera.armed || !camera.fresh(millis()))) return false;
  if ((owner == Input::Joystick) != (driveMode == DriveMode::Joystick)) return false;
  if (owner != Input::Joystick && appNeedsRelease) return false;
  if (static_cast<int32_t>(at - modeChangedAt) < 0) return false;
  updateObstacleLimits();
  const ToolcartMotion::Limited limit = sensorMotionLimit(wheel.stick);
  if (limit.blocked) {
    stopHold = StopHold::Inhibited;
    if (owner == Input::Camera) camera.reset(false, millis());
    joystickArm.reset();
    Serial.printf("Movement blocked: %s. Release the control before trying again.\n", limit.reason);
    return false;
  }
  axis = AxisTrial{};
  axis.wheel = &wheel;
  axis.powered = true;
  axis.manual = held;
  axis.owner = owner;
  axis.lastInput = at;
  stopType1 = Reply{};
  centerCheck = CenterCheck::NeedFrame;
  setAxisPhase(AxisPhase::Step);
  return true;
}

void manualInput(char key, Input source, uint32_t receivedAt) {
  if (driveMode != DriveMode::App || appNeedsRelease ||
      static_cast<int32_t>(receivedAt - modeChangedAt) < 0) return;
  const char keys[] = "FBLR";
  const char* letter = std::strchr(keys, key);
  if (!letter && key != 'K') return;
  const WheelCommand* direction = letter ? &kWheelCommands[1 + (letter - keys)] : nullptr;
  const uint32_t now = millis();
  if (elapsed(now, receivedAt, kHoldMs)) return;
  if (axis.manual && (axis.phase == AxisPhase::Ready || axis.phase == AxisPhase::Step)) {
    if (axis.owner != source) return;
    if (elapsed(now, axis.lastInput, kHoldMs) || elapsed(now, lastStatus, 2 * kPollMs) ||
        elapsed(now, lastTx, 2 * kPollMs)) {
      stopManualInput("control or feedback expired");
      return;
    }
    axis.lastInput = receivedAt;
    if (direction && direction != axis.wheel) {
      // The previous direction may still be active. Send center and wait for a
      // fresh, unrestricted reply before applying the newly requested direction.
      axis.wheel = direction;
      setAxisPhase(AxisPhase::Ready);
    }
    return;
  }
  if (!direction || stopHold != StopHold::None || !neutralReady()) return;
  startWheel(*direction, true, source, receivedAt);
}

void requestNeutral() {
  if (driveMode == DriveMode::Camera) camera.reset(false, millis());
  if (axis.phase != AxisPhase::Idle) restoreAxis("STOP requested");
  stopHold = StopHold::None;
  if (driveMode == DriveMode::App) appNeedsRelease = false;
  joystickArm.reset();
}

void requestOff() {
  camera.reset(false, millis());
  cancelDiagnostic();
  if (axis.phase != AxisPhase::Idle) {
    axis.shutdownAfter = true;
    restoreAxis("OFF requested");
  } else if (stage == Stage::Neutral) {
    if (latestType1.hasStatus && !elapsed(millis(), lastStatus, 2 * kPollMs) &&
        (latestType1.status & (kDriveInhibited | kPowerDownNow)) == kDriveInhibited) {
      beginPowerPress();
    } else {
      shutdownPending = true;
    }
  } else if (stage == Stage::WakeForBoot || stage == Stage::RelayRelease || stage == Stage::Startup) {
    shutdownPending = true;
    if (stage == Stage::WakeForBoot) {
      digitalWrite(kWakeRelay, LOW);
      stage = Stage::RelayRelease;
      stageStarted = millis();
    }
  } else if (stage == Stage::PulseOnly) {
    stopOutput(Stage::Idle, "Wake pulse canceled. Controller power state unknown.");
  }
}

const char* remoteStatus() {
  if (stage == Stage::Fault) return "FAULT";
  if (stage == Stage::Idle) return "IDLE";
  if (shutdownPending || axis.shutdownAfter || stage == Stage::PowerPress ||
      stage == Stage::PowerRelease || stage == Stage::PowerConfirm) return "POWERING OFF";
  if (stage != Stage::Neutral) return "STARTING";
  if (offUnconfirmed) return "OFF UNCONFIRMED";
  if (axis.phase == AxisPhase::Restore) return "CENTERING";
  if (axis.phase == AxisPhase::Ready) return "CHECKING CENTER";
  if (axis.phase == AxisPhase::Step) {
    if (axis.wheel && appliedScale < 1000) return "SLOWING";
    return axis.wheel ? axis.wheel->name : "AXIS TEST";
  }
  if (hardRestriction(latestType1)) return "RESTRICTED";
  if (present(latestType1, kTemporaryDrive)) return "TEMP DRIVE MOD";
  if (driveMode == DriveMode::Camera) {
    if (!camera.armed) return "CAM PAUSED";
    if (!camera.fresh(millis())) return "CAMERA WAIT";
    if (!camera.tracking) return "TARGET LOST";
    return "CAM READY";
  }
  if (stopHold != StopHold::None || appNeedsRelease) return "RELEASE TO REARM";
  if (latestType1.hasStatus && (latestType1.status & kDriveInhibited)) return "DRIVE INHIBITED";
  if (driveMode == DriveMode::Joystick) {
    if (!joystickCalibrated) return "JOY CAL NEEDED";
    if (!joystickArm.armed()) return "CENTER JOYSTICK";
    if (neutralReady()) return "JOY READY";
  }
  return neutralReady() ? "READY" : "WAITING FOR STATUS";
}

void runCommand(const char* command) {
  if (!std::strncmp(command, "CAM2 ", 5)) { receiveCamera(command + 5); return; }
  if (!std::strcmp(command, "CAMFAULT")) {
    if (driveMode == DriveMode::Camera) requestNeutral();
    return;
  }
  if (!std::strcmp(command, "CAMSTATUS")) {
    Serial.printf("CAMSTATUS armed=%d fresh=%d tracking=%d x=%d y=%d\n",
                  camera.armed, camera.fresh(millis()), camera.tracking,
                  int(camera.x), int(camera.y));
    return;
  }
  if (!std::strcmp(command, "MODE")) { toggleDriveMode(); return; }
  if (!std::strcmp(command, "MODE APP")) { setDriveMode(DriveMode::App); return; }
  if (!std::strcmp(command, "MODE JOY")) { setDriveMode(DriveMode::Joystick); return; }
  if (!std::strcmp(command, "MODE CAMERA")) { setDriveMode(DriveMode::Camera); return; }
  if (!std::strcmp(command, "JOY")) { reportJoystick(); return; }
  if (!std::strcmp(command, "JOYCAL")) {
    if (stage != Stage::Idle) Serial.println("JOYCAL requires the controller session OFF/IDLE.");
    else calibrateJoystick();
    return;
  }
  if (!std::strcmp(command, "SENSORS")) { reportSensors(); return; }
  if (!std::strncmp(command, "SPEED ", 6) && command[6] >= '1' && command[6] <= '5' && !command[7]) {
    if (axis.phase == AxisPhase::Idle && (stage == Stage::Idle || neutralReady())) {
      panelSpeed = static_cast<uint8_t>(command[6] - '0');
      Serial.printf("Speed setting: %u\n", unsigned(panelSpeed));
    } else Serial.println("Release and wait for READY before changing speed.");
    return;
  }
  if (!std::strcmp(command, "D") || !std::strcmp(command, "OFF")) { requestOff(); return; }
  if (!std::strcmp(command, "N") || !std::strcmp(command, "STOP")) { requestNeutral(); return; }
  if (command[0] && !command[1] && std::strchr("FBLRK", command[0])) {
    manualInput(command[0], Input::Usb, millis());
    return;
  }
  if (!std::strcmp(command, "PAIR")) {
    if (pairingPasskey) Serial.printf("SharkChair pairing code: %06lu\n", static_cast<unsigned long>(pairingPasskey));
    return;
  }
  if (!std::strcmp(command, "Q") || !std::strcmp(command, "STATUS")) {
    Serial.println(remoteStatus());
    Serial.printf("Mode=%s speed=%u\n", modeName(driveMode), unsigned(panelSpeed));
    reportSensors();
    return;
  }
  if (!std::strcmp(command, "A") || !std::strcmp(command, "ON")) command = "BOOT";
  const WheelCommand* wheel = nullptr;
  for (const auto& candidate : kWheelCommands) {
    if (std::strcmp(command, candidate.name) == 0) {
      wheel = &candidate;
      break;
    }
  }
  const bool benchStep = std::strcmp(command, "BENCHSTEP") == 0;
  if (benchStep) {
    Serial.println("Raw powered BENCHSTEP disabled; use the obstacle-limited FWD/REV trials.");
    return;
  }
  if (wheel || benchStep || std::strcmp(command, "AXISTEST") == 0) {
    if (driveMode != DriveMode::App || appNeedsRelease) {
      Serial.println("USB motion requires MODE APP and release/N.");
    } else if (stopHold != StopHold::None || !neutralReady()) {
      Serial.printf("Command needs READY. Remote: %s.\n", remoteStatus());
      printType1("DECLINED", latestType1);
    } else if (wheel) {
      if (startWheel(*wheel, false, Input::Usb, millis()))
        Serial.printf("%s requested with obstacle limits. STOP cancels.\n", wheel->name);
    } else if (benchStep && liveTrialUsed) {
      Serial.println("Powered trial already used in this BOOT session.");
    } else {
      axis = AxisTrial{};
      axis.powered = benchStep;
      centerCheck = CenterCheck::NeedFrame;
      if (benchStep) liveTrialUsed = true;
      setAxisPhase(AxisPhase::Ready);
      Serial.println(benchStep ? "Bench trial: requesting drivable status at center."
                               : "Axis preview: Remote Inhibit held.");
    }
  } else if (std::strcmp(command, "WHY") == 0) {
    if (latestType1.hasStatus) {
      Serial.printf("Last Type 1 received %lu ms ago.\n",
                    static_cast<unsigned long>(millis() - lastStatus));
      printType1("LAST", latestType1);
    } else {
      Serial.println("No Type 1 captured this session.");
    }
    if (stopType1.hasStatus) printType1("BLOCK", stopType1);
    else Serial.println("No wheel restriction captured for a trial this session.");
  } else if (axis.phase != AxisPhase::Idle && std::strcmp(command, "ABORT") != 0) {
    Serial.println("Movement already active. N requests neutral.");
  } else if (std::strcmp(command, "PING") == 0 || std::strcmp(command, "HORNTEST") == 0) {
    const bool ping = std::strcmp(command, "PING") == 0;
    if (stage != Stage::Neutral || shutdownPending || offUnconfirmed) {
      Serial.println("No active neutral session. No test sent; physical power state unknown.");
    } else if (diagnostic != Diagnostic::None) {
      Serial.println("Test already in progress.");
    } else if (!ping && (lastPrintedStatus < 0 || elapsed(millis(), lastStatus, kStatusTimeoutMs) ||
                         (lastPrintedStatus & (kSystemState | kPowerDownNow)) || lastHornStatus)) {
      Serial.println("HORNTEST needs fresh status, horn off, and a powered neutral session.");
    } else {
      if (ping) diagnostic = Diagnostic::PingQueued;
      else diagnostic = (lastPrintedStatus & kDriveInhibited) ? Diagnostic::HornQueued : Diagnostic::HornCentering;
      diagnosticStarted = millis();
      sawHornOn = false;
    }
  } else if (std::strcmp(command, "ABORT") == 0) {
    stopOutput(Stage::Fault, "Outputs released. Disconnect controller power before retrying.");
  } else if (std::strcmp(command, "PULSE") == 0 && stage == Stage::Idle) {
    startPulse(Stage::PulseOnly);
  } else if (std::strcmp(command, "PULSE2") == 0 && stage == Stage::Idle) {
    startPulse(Stage::PulseOnly);
  } else if (std::strcmp(command, "BOOT2") == 0 && stage == Stage::Idle) {
    startPulse(Stage::WakeForBoot);
  } else if (std::strcmp(command, "BOOTBIAS") == 0 && stage == Stage::Idle) {
    startPulse(Stage::WakeForBoot);
  } else if (std::strcmp(command, "BOOT") == 0 && stage == Stage::Idle) {
    startPulse(Stage::WakeForBoot);
  } else {
    Serial.printf("Command unavailable in %s. Use A, D, F, B, L, R, N, Q or WHY.\n", remoteStatus());
  }
}

void readCommands() {
  static char line[64]{};
  static size_t length = 0;
  static bool tooLong = false;
  for (int remaining = 32; remaining > 0 && Serial.available(); --remaining) {
    const int byte = Serial.read();
    if (byte == '\r' || byte == '\n') {
      while (length > 0 && std::isspace(static_cast<unsigned char>(line[length - 1]))) {
        --length;
      }
      line[length] = '\0';
      size_t start = 0;
      while (start < length && std::isspace(static_cast<unsigned char>(line[start]))) {
        ++start;
      }
      if (tooLong) {
        Serial.println("Invalid or oversized command.");
      } else if (start < length) {
        runCommand(line + start);
      }
      length = 0;
      tooLong = false;
    } else if (byte == '\b' || byte == 127) {
      if (length > 0) {
        --length;
      }
    } else if ((byte == '\t' || (byte >= 32 && byte <= 126)) &&
               length < sizeof(line) - 1 && !tooLong) {
      line[length++] = static_cast<char>(std::toupper(static_cast<unsigned char>(byte)));
    } else {
      tooLong = true;
    }
  }
}

constexpr char kServiceId[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char kWriteId[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char kNotifyId[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
portMUX_TYPE phoneLock = portMUX_INITIALIZER_UNLOCKED;
struct PhoneInput {
  char protectionRequest = 0;  // '+' enables, '-' bypasses
  bool protectionReport = false;
  uint8_t modeRequest = 0;  // 1 APP, 2 JOY, 3 toggle, 4 CAMERA; applied only in the main loop.
  bool off = false, neutral = false, lost = false, on = false, query = false;
  char direction = 0;
  uint32_t directionAt = 0, keepAt = 0;
  bool keep = false;
  bool panel = false, modePanel = false, hornOff = false, hornOn = false;
  uint8_t speed = 0;
  uint32_t hornAt = 0, stickAt = 0;
  char stickEvent = 0;
  int x = 0, y = 0;
};
PhoneInput phoneInput;
bool phoneConnected = false;
bool forceStatus = false;
QueueHandle_t statusQueue = nullptr;
BLECharacteristic* phoneTx = nullptr;

void receivePhone(char key, uint32_t now) {
  portENTER_CRITICAL(&phoneLock);
  if (phoneConnected) {
    switch (key) {
      case 'D': phoneInput.off = true; phoneInput.query = true; break;
      case 'N': phoneInput.neutral = true; phoneInput.query = true; break;
      case 'A': phoneInput.on = true; phoneInput.query = true; break;
      case 'Q': phoneInput.query = true; break;
      case 'V': phoneInput.panel = true; phoneInput.query = true; break;
      case 'Z':
        phoneInput.protectionReport = true;
        phoneInput.modePanel = true;
        phoneInput.panel = true;
        phoneInput.query = true;
        break;
      case 'W': phoneInput.panel = true; phoneInput.modePanel = true; phoneInput.query = true; break;
      case 'M': phoneInput.modeRequest = 3; phoneInput.query = true; break;
      case 'H': break;  // Horn removed from the phone controls.
      case 'T': phoneInput.hornOff = true; break;
      case '1': case '2': case '3': case '4': case '5':
        phoneInput.speed = key - '0'; phoneInput.query = true; break;
      case 'K': phoneInput.keep = true; phoneInput.keepAt = now; break;
      case 'F': case 'B': case 'L': case 'R':
        phoneInput.direction = key; phoneInput.directionAt = now; phoneInput.query = true; break;
    }
  }
  portEXIT_CRITICAL(&phoneLock);
}

class PhoneWrites : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    const std::string value = characteristic->getValue();
    if (value.size() == 3 && (value[0] == 'J' || value[0] == 'U')) {
      const int x = static_cast<uint8_t>(value[1]) - 100;
      const int y = static_cast<uint8_t>(value[2]) - 100;
      if (x < -100 || x > 100 || y < -100 || y > 100 || x*x + y*y > 10150) return;
      const uint32_t at = millis();
      portENTER_CRITICAL(&phoneLock);
      if (phoneConnected) {
        // A coalesced update may refine a pending start, never create one.
        if (phoneInput.stickEvent != 'J') phoneInput.stickEvent = value[0];
        phoneInput.x = x; phoneInput.y = y; phoneInput.stickAt = at;
      }
      portEXIT_CRITICAL(&phoneLock);
      return;
    }
    if (value == "SENSORS ON" || value == "SENSORS OFF") {
      portENTER_CRITICAL(&phoneLock);
      if (phoneConnected) {
        phoneInput.protectionRequest = value == "SENSORS ON" ? '+' : '-';
        phoneInput.query = true;
      }
      portEXIT_CRITICAL(&phoneLock);
      return;
    }
    if (value == "MODE APP" || value == "MODE JOY" || value == "MODE CAMERA" || value == "MODE") {
      portENTER_CRITICAL(&phoneLock);
      if (phoneConnected) {
        phoneInput.modeRequest = value == "MODE APP" ? 1 : (value == "MODE JOY" ? 2 : (value == "MODE CAMERA" ? 4 : 3));
        phoneInput.query = true;
      }
      portEXIT_CRITICAL(&phoneLock);
      return;
    }
    const char whitespace[] = " \t\r\n";
    const size_t letter = value.find_first_not_of(whitespace);
    if (letter == std::string::npos ||
        value.find_first_not_of(whitespace, letter + 1) != std::string::npos) return;
    receivePhone(static_cast<char>(std::toupper(static_cast<unsigned char>(value[letter]))), millis());
  }
};

class PhoneLink : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    portENTER_CRITICAL(&phoneLock);
    phoneConnected = true;
    phoneInput.query = true;
    portEXIT_CRITICAL(&phoneLock);
  }
  void onDisconnect(BLEServer*) override {
    portENTER_CRITICAL(&phoneLock);
    const bool pendingOff = phoneInput.off;
    const bool pendingNeutral = phoneInput.neutral;
    phoneInput = PhoneInput{};
    phoneInput.off = pendingOff;
    phoneInput.neutral = pendingNeutral;
    phoneInput.lost = true;
    phoneConnected = false;
    portEXIT_CRITICAL(&phoneLock);
    BLEDevice::startAdvertising();
  }
};

class PhonePairing : public BLESecurityCallbacks {
  uint32_t onPassKeyRequest() override { return pairingPasskey; }
  void onPassKeyNotify(uint32_t code) override {
    Serial.printf("Phone pairing code: %06lu\n", static_cast<unsigned long>(code));
  }
  bool onConfirmPIN(uint32_t) override { return false; }
  bool onSecurityRequest() override { return true; }
  void onAuthenticationComplete(esp_ble_auth_cmpl_t result) override {
    Serial.println(result.success ? "Phone authenticated." : "Phone authentication failed.");
  }
};

void applyPanelStick(const PhoneInput& event) {
  const uint32_t now = millis();
  if (driveMode != DriveMode::App || static_cast<int32_t>(event.stickAt - modeChangedAt) < 0 ||
      elapsed(now, event.stickAt, kHoldMs)) return;
  if (event.x*event.x + event.y*event.y < 13*13) { requestNeutral(); return; }
  if (appNeedsRelease) return;
  const bool active = axis.manual && axis.owner == Input::Phone && axis.wheel == &panelStick &&
                      (axis.phase == AxisPhase::Step || axis.phase == AxisPhase::Ready);
  if (active) {
    if (elapsed(now, axis.lastInput, kHoldMs) || elapsed(now, lastStatus, 2*kPollMs) ||
        elapsed(now, lastTx, 2*kPollMs)) { stopManualInput("joystick input expired"); return; }
    axis.lastInput = event.stickAt;
  } else {
    if (event.stickEvent != 'J' || stopHold != StopHold::None || !neutralReady()) return;
  }
  const Stick target = ToolcartMotion::fromDirection(event.x, event.y);
  if (active && axis.phase == AxisPhase::Step) {
    const int dx = int(panelStick.stick.x) - kTakeoverCenter.x;
    const int dy = int(panelStick.stick.y) - kTakeoverCenter.y;
    if (dx * (int(target.x) - kTakeoverCenter.x) + dy * (int(target.y) - kTakeoverCenter.y) < 0)
      setAxisPhase(AxisPhase::Ready);
  }
  panelStick.stick = target;
  if (!active) startWheel(panelStick, true, Input::Phone, event.stickAt);
}

void servicePhone() {
  portENTER_CRITICAL(&phoneLock);
  const PhoneInput next = phoneInput;
  phoneInput = PhoneInput{};
  portEXIT_CRITICAL(&phoneLock);
  if (next.query) forceStatus = true;
  if (next.lost) { panelHorn = false; panelConnected = false; panelModeReports = false; panelProtectionReports = false; }
  if (next.panel) {
    panelConnected = true;
    panelProtectionReports = next.protectionReport;
  }
  if (next.modePanel) { panelModeReports = true; }
  if (next.hornOff || next.neutral || next.off || elapsed(millis(), hornInputAt, kHoldMs)) panelHorn = false;
  if (next.off) { requestOff(); return; }
  if (next.neutral || (next.lost && driveMode == DriveMode::Camera)) {
    requestNeutral();
    return;
  }
  if (!next.lost && next.protectionRequest == '+') {
    sensorLimitsEnabled = true;
    checkObstacleStop();
  } else if (!next.lost && next.protectionRequest == '-' && axis.phase == AxisPhase::Idle &&
             diagnostic == Diagnostic::None && !shutdownPending &&
             (stage == Stage::Idle || stage == Stage::Neutral)) {
    sensorLimitsEnabled = false;
  }
  if (next.modeRequest) {
    if (next.modeRequest == 3) toggleDriveMode();
    else setDriveMode(next.modeRequest == 1 ? DriveMode::App : (next.modeRequest == 4 ? DriveMode::Camera : DriveMode::Joystick));
    return;
  }
  if (next.lost && axis.manual && axis.owner == Input::Phone) {
    stopManualInput("phone disconnected");
  }
  if (next.lost) return;
  if (next.on && stage == Stage::Idle) { startPulse(Stage::WakeForBoot); return; }
  if (panelConnected) {
    if (next.speed && axis.phase == AxisPhase::Idle && stage == Stage::Neutral && neutralReady())
      panelSpeed = next.speed;
    if (next.hornOn && !next.hornOff && stage == Stage::Neutral && !shutdownPending &&
        !offUnconfirmed && !elapsed(millis(), next.hornAt, kHoldMs)) {
      panelHorn = true;
      hornInputAt = next.hornAt;
    }
    if (next.stickEvent) applyPanelStick(next);
  }
  if (next.direction) manualInput(next.direction, Input::Phone, next.directionAt);
  // A heartbeat never starts movement. Avoid moving the lease timestamp backwards.
  if (next.keep && (!next.direction || int32_t(next.keepAt - next.directionAt) >= 0)) {
    manualInput('K', Input::Phone, next.keepAt);
  }
}

void clearPendingPhoneMotion() {
  portENTER_CRITICAL(&phoneLock);
  phoneInput.direction = 0;
  phoneInput.keep = false;
  phoneInput.stickEvent = 0;
  phoneInput.hornOn = false;
  portEXIT_CRITICAL(&phoneLock);
}

void setDriveMode(DriveMode mode) {
  if (driveMode == mode) {
    Serial.printf("Mode already %s.\n", modeName(mode));
    return;
  }
  if (axis.phase != AxisPhase::Idle) restoreAxis("mode changed", StopHold::Inhibited);
  cancelDiagnostic();
  stopHold = StopHold::Inhibited;
  driveMode = mode;
  camera.reset(mode == DriveMode::Camera, millis());
  modeChangedAt = millis();
  appNeedsRelease = mode == DriveMode::App;
  panelHorn = false;
  panelSpeed = 1;
  // Keep an active command's identity until its Restore reply arrives.
  // Every later analog start replaces the target before startWheel().
  joystickArm.reset();
  clearPendingPhoneMotion();
  forceStatus = true;
  Serial.printf("Mode=%s. %s Speed reset to 1.\n", modeName(mode),
      mode == DriveMode::App ? "Release phone control or send N to rearm."
                            : (mode == DriveMode::Joystick ? "Center the physical joystick to rearm."
                                            : "Camera selected. Waiting for fresh target frames."));
}

void toggleDriveMode() {
  setDriveMode(driveMode == DriveMode::App ? DriveMode::Joystick :
               (driveMode == DriveMode::Joystick ? DriveMode::Camera : DriveMode::App));
}

bool calibrateJoystick() {
  joystickArm.reset();
  long sumX = 0, sumY = 0;
  int minX = 4095, maxX = 0, minY = 4095, maxY = 0;
  for (int i = 0; i < 32; ++i) {
    const int x = analogRead(kJoystickX), y = analogRead(kJoystickY);
    sumX += x; sumY += y;
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
    delay(1);  // Called only before bus startup, never in a live session.
  }
  const int x = sumX / 32, y = sumY / 32;
  joystickCalibrated = x >= 1200 && x <= 2900 && y >= 1200 && y <= 2900 &&
      maxX - minX <= 150 && maxY - minY <= 150;
  if (joystickCalibrated) { joystickCenterX = x; joystickCenterY = y; }
  Serial.printf("Joystick calibration: %s center=%d,%d. Keep stick released during calibration.\n",
                joystickCalibrated ? "OK" : "FAILED", x, y);
  return joystickCalibrated;
}

void reportJoystick() {
  const auto value = ToolcartJoystick::normalize(joystickRawX, joystickRawY,
      joystickCenterX, joystickCenterY, kInvertJoystickX, kInvertJoystickY);
  Serial.printf("JOY raw=%d,%d center=%d,%d x=%d y=%d cal=%d armed=%d mode=%s\n",
      joystickRawX, joystickRawY, joystickCenterX, joystickCenterY, value.x, value.y,
      joystickCalibrated, joystickArm.armed(), modeName(driveMode));
}

void serviceJoystick() {
  const uint32_t now = millis();
  if (!elapsed(now, lastJoystickSample, kJoystickSampleMs)) return;
  lastJoystickSample = now;
  int sumX = 0, sumY = 0;
  for (int i = 0; i < 4; ++i) { sumX += analogRead(kJoystickX); sumY += analogRead(kJoystickY); }
  joystickRawX = sumX / 4;
  joystickRawY = sumY / 4;
  if (driveMode != DriveMode::Joystick || !joystickCalibrated || stage != Stage::Neutral ||
      shutdownPending || offUnconfirmed || diagnostic != Diagnostic::None || axis.shutdownAfter) {
    joystickArm.reset();
    return;
  }
  const auto value = ToolcartJoystick::normalize(joystickRawX, joystickRawY,
      joystickCenterX, joystickCenterY, kInvertJoystickX, kInvertJoystickY);
  const bool centered = value.x == 0 && value.y == 0;
  const bool active = axis.manual && axis.owner == Input::Joystick && axis.wheel == &localStick &&
      (axis.phase == AxisPhase::Step || axis.phase == AxisPhase::Ready);
  if (centered) {
    if (active || stopHold != StopHold::None) requestNeutral();
    joystickArm.update(true, neutralReady(), now);
    return;
  }
  joystickArm.update(false, active || neutralReady(), now);
  if (!joystickArm.armed() || stopHold != StopHold::None) return;
  if (active) {
    if (elapsed(now, axis.lastInput, kHoldMs) || elapsed(now, lastStatus, 2*kPollMs) ||
        elapsed(now, lastTx, 2*kPollMs)) { stopManualInput("joystick or feedback expired"); return; }
    axis.lastInput = now;
  } else if (!neutralReady()) {
    joystickArm.reset();
    return;
  }
  const Stick target = ToolcartMotion::fromPercent(value.x, value.y);
  if (active && axis.phase == AxisPhase::Step) {
    const int dx = int(localStick.stick.x) - kTakeoverCenter.x;
    const int dy = int(localStick.stick.y) - kTakeoverCenter.y;
    if (dx * (int(target.x) - kTakeoverCenter.x) + dy * (int(target.y) - kTakeoverCenter.y) < 0)
      setAxisPhase(AxisPhase::Ready);
  }
  localStick.stick = target;
  if (!active) startWheel(localStick, true, Input::Joystick, now);
}

void receiveCamera(const char* command) {
  // token, frame number, detected flag, steering percent, forward percent.
  long long fields[5];
  const char* cursor = command;
  for (int i = 0; i < 5; ++i) {
    if (!*cursor || *cursor == ' ') return;
    char* end = nullptr;
    errno = 0;
    fields[i] = std::strtoll(cursor, &end, 10);
    if (errno == ERANGE || end == cursor) return;
    if (i < 4) {
      if (*end != ' ') return;
      cursor = end + 1;
    } else if (*end) return;
  }
  if (fields[0] < 0 || fields[0] > UINT32_MAX || fields[1] < 0 || fields[1] > UINT32_MAX ||
      fields[2] < 0 || fields[2] > 1 || fields[3] < -15 || fields[3] > 15 ||
      fields[4] < 0 || fields[4] > 35) return;
  if (camera.accept(uint32_t(fields[0]), uint32_t(fields[1]), int(fields[2]),
                    int(fields[3]), int(fields[4]), millis())) {
    Serial.printf("CAMRX %lu x=%d y=%d found=%d\n", static_cast<unsigned long>(fields[0]),
                  int(fields[3]), int(fields[4]), int(fields[2]));
  }
}

void serviceCamera() {
  const uint32_t now = millis();
  // Queries also run outside Camera mode to verify the USB link before driving.
  if (camera.query(now))
    Serial.printf("CAMQ %lu\n", static_cast<unsigned long>(camera.token));
  camera.tick(now);
  if (driveMode != DriveMode::Camera) return;
  if (camera.armed && (stage == Stage::Fault || shutdownPending || offUnconfirmed))
    camera.reset(false, now);
  if (stage != Stage::Neutral) {
    camera.x = camera.y = 0;
    return;
  }
  const bool active = axis.owner == Input::Camera &&
      (axis.phase == AxisPhase::Step || axis.phase == AxisPhase::Ready);
  if (!camera.armed || !camera.fresh(now)) {
    if (active) restoreAxis("camera unavailable");
    return;
  }
  // Restrictions and motor feedback failures latch a pause until the user
  // deliberately leaves Camera mode and selects it again.
  if (hardRestriction(latestType1) || present(latestType1, kTemporaryDrive) ||
      (latestType1.status & (kSystemState | kPowerDownNow))) {
    camera.reset(false, now);
    if (active) restoreAxis("camera drive restricted", StopHold::Inhibited);
    return;
  }
  if (active && (elapsed(now, lastStatus, 2*kPollMs) || elapsed(now, lastTx, 2*kPollMs))) {
    restoreAxis("camera motor feedback expired", StopHold::Inhibited);
    return;
  }
  const int x = int(std::lround(camera.x));
  const int y = int(std::lround(camera.y));
  if (y == 0) {
    if (active) restoreAxis("camera target reached or lost");
    return;
  }
  if (axis.phase == AxisPhase::Restore) return;
  if (!active) {
    if (axis.phase != AxisPhase::Idle || !camera.tracking) return;
    // Clear the mode-entry hold only after three fresh target observations.
    // Any subsequent obstacle/fault hold disarms camera tracking.
    stopHold = StopHold::None;
    if (!neutralReady()) return;
  }
  cameraStick.stick = ToolcartMotion::fromPercent(x, y);
  if (active) axis.lastInput = camera.sampleAt;
  else startWheel(cameraStick, true, Input::Camera, now);
}

void updateObstacleLimits() {
  ToolcartMotion::Observation observations[3];
  int32_t slowdownDistances[3];
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 3; ++i) {
    const auto& state = sensorReceiver.sensor(i);
    // Requested policy: a fresh NO_ECHO permits movement. It is NOT a measured
    // clearance and cannot distinguish an open path from a failed/unplugged sensor.
    // Use the full-command boundary only for the limiter; retain NO_ECHO/-1 in
    // the receiver and diagnostics. Freshness and all other status checks remain.
    const bool noEcho = state.reading.status == Toolcart::STATUS_NO_ECHO;
    observations[i] = {!sensorDrainPending && sensorReceiver.fresh(i, now) &&
        (state.reading.status == Toolcart::STATUS_OK || noEcho),
        noEcho ? ToolcartMotion::SLOW_MM : state.reading.distanceMm};
    slowdownConfirmation[i].observe(observations[i].valid, noEcho,
                                    state.sequence, state.reading.distanceMm);
    slowdownDistances[i] = slowdownConfirmation[i].distanceMm();
  }
  obstacleLimiter.update(observations, slowdownDistances);
}

void checkObstacleStop() {
  updateObstacleLimits();
  if (axis.powered && axis.wheel && (axis.phase == AxisPhase::Ready || axis.phase == AxisPhase::Step)) {
    const auto limit = sensorMotionLimit(axis.wheel->stick);
    if (limit.blocked) restoreAxis(limit.reason, StopHold::Inhibited);
  }
}

void serviceSensors() {
  const uint32_t now = millis();
  // Check expiration BEFORE buffered packets can replace the old readings.
  checkObstacleStop();
  if (elapsed(now, lastSensorService, kSensorServiceStallMs) || Serial1.available() > 128) {
    sensorReceiver.resetStream();
    sensorDrainPending = true;
    ++sensorBacklogResets;
    checkObstacleStop();
  }
  lastSensorService = now;
  if (sensorDrainPending) {
    for (int budget = 256; budget > 0 && Serial1.available(); --budget) Serial1.read();
    if (!Serial1.available()) sensorDrainPending = false;
  } else {
    const uint32_t errorsBefore = sensorReceiver.stats().badFrames;
    sensorReceiver.tick(now);
    if (sensorReceiver.stats().badFrames != errorsBefore) {
      sensorReceiver.invalidateReadings();
      checkObstacleStop();
    }
    for (int budget = 128; budget > 0 && Serial1.available(); --budget) {
      const int value = Serial1.read();
      if (value < 0) break;
      const uint32_t oldErrors = sensorReceiver.stats().badFrames;
      const uint32_t oldGaps = sensorReceiver.stats().gapEvents;
      const uint32_t oldResets = sensorReceiver.stats().resets;
      const bool accepted = sensorReceiver.feed(static_cast<uint8_t>(value), millis());
      const bool lostIntegrity = sensorReceiver.stats().badFrames != oldErrors ||
          sensorReceiver.stats().gapEvents != oldGaps || sensorReceiver.stats().resets != oldResets;
      if (lostIntegrity) {
        sensorReceiver.invalidateReadings();
        checkObstacleStop();
      } else if (accepted) {
        // A near/invalid sample cannot be hidden by a later clear sample in this batch.
        checkObstacleStop();
      }
    }
  }
  checkObstacleStop();
}

void reportSensors() {
  if (!sensorLimitsEnabled) Serial.println("SENSOR LIMITS BYPASSED: readings below are diagnostic only.");
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 3; ++i) {
    const auto& state = sensorReceiver.sensor(i);
    Serial.printf("%s=", Toolcart::sensorName(i));
    if (!sensorReceiver.fresh(i, now)) Serial.print("STALE/WAIT");
    else if (state.reading.status != Toolcart::STATUS_OK) Serial.print(Toolcart::statusText(state.reading.status));
    else Serial.printf("%.1fcm", state.reading.distanceMm / 10.0);
    Serial.print(i == 2 ? "\n" : " | ");
  }
  const auto& stats = sensorReceiver.stats();
  Serial.printf("Slowdown confirmation FL=%u FR=%u R=%u / %u samples\n",
      unsigned(slowdownConfirmation[0].count()), unsigned(slowdownConfirmation[1].count()),
      unsigned(slowdownConfirmation[2].count()), unsigned(ToolcartMotion::SLOW_CONFIRM_SAMPLES));
  Serial.printf("Limits front=%u/1000 rear=%u/1000; frames=%lu bad=%lu gaps=%lu backlog_resets=%lu\n",
      unsigned(obstacleLimiter.frontScale()), unsigned(obstacleLimiter.rearScale()),
      static_cast<unsigned long>(stats.accepted), static_cast<unsigned long>(stats.badFrames),
      static_cast<unsigned long>(stats.gapEvents), static_cast<unsigned long>(sensorBacklogResets));
}

struct Notification {
  const char* status;
  uint8_t speed, fuel;
  bool panel, horn, modeReport, joystickMode, cameraMode;
  bool protectionReport, protectionEnabled;
};

std::string panelPayload(const Notification& message) {
  // W requests the mode-aware protocol; V retains the working older app format.
  std::string report(message.modeReport ? "^" : "~");
  if (message.protectionReport) report = "!";
  if (message.modeReport) report.push_back(message.cameraMode ? 'C' : (message.joystickMode ? 'J' : 'A'));
  report.push_back(char('0' + message.speed));
  report.push_back(char('A' + message.fuel));  // 0..18, 19 = unavailable
  const bool flag = message.protectionReport ? message.protectionEnabled : message.horn;
  report.push_back(flag ? '1' : '0');
  const char* status = message.status;
  if (std::strcmp(status, "WAITING FOR STATUS") == 0) status = "WAIT STATUS";
  if (message.modeReport && std::strcmp(status, "RELEASE TO REARM") == 0) status = "RELEASE CONTROL";
  report += status;  // At most 20 bytes, including the five-byte mode-aware header.
  return report;
}

void notifyWorker(void*) {
  Notification message{};
  for (;;) {
    if (xQueueReceive(statusQueue, &message, portMAX_DELAY) != pdTRUE) continue;
    portENTER_CRITICAL(&phoneLock);
    const bool connected = phoneConnected;
    portEXIT_CRITICAL(&phoneLock);
    if (connected) {
      if (message.panel) {
        phoneTx->setValue(panelPayload(message));
      } else phoneTx->setValue(std::string(message.status));
      phoneTx->notify();
    }
  }
}

void publishStatus() {
  static const char* previous = nullptr;
  const char* message = remoteStatus();
  const bool changed = previous == nullptr || std::strcmp(message, previous) != 0;
  if (changed) Serial.printf("Remote: %s\n", message);
  static uint32_t lastReport = 0;
  if ((changed || forceStatus || (panelConnected && elapsed(millis(), lastReport, 250))) && statusQueue) {
    const bool fresh = stage == Stage::Neutral && latestType1.hasStatus &&
                       !elapsed(millis(), lastStatus, kStatusTimeoutMs);
    uint8_t fuel = fresh ? (latestType1.data[0] & 31) : 19;
    if (fuel > 18) fuel = 19;
    const Notification report{message,panelSpeed,fuel,panelConnected,fresh && lastHornStatus,
                              panelModeReports,driveMode == DriveMode::Joystick,driveMode == DriveMode::Camera,
                              panelProtectionReports,sensorLimitsEnabled};
    xQueueOverwrite(statusQueue, &report);
    lastReport = millis();
  }
  previous = message;  // All possible messages have static lifetime.
  forceStatus = false;
}

void setupPhone() {
  BLEDevice::init("SharkChair");
  BLEDevice::setEncryptionLevel(ESP_BLE_SEC_ENCRYPT_MITM);
  BLEDevice::setSecurityCallbacks(new PhonePairing());
  BLESecurity security;
  security.setAuthenticationMode(ESP_LE_AUTH_REQ_SC_MITM_BOND);
  security.setCapability(ESP_IO_CAP_OUT);
  security.setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  security.setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  pairingPasskey = 100000 + esp_random() % 900000;
  if (esp_ble_gap_set_security_param(ESP_BLE_SM_SET_STATIC_PASSKEY, &pairingPasskey,
                                     sizeof(pairingPasskey)) != ESP_OK) {
    pairingPasskey = 0;
    Serial.println("Phone pairing setup failed. USB controls available.");
    return;
  }
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new PhoneLink());
  BLEService* service = server->createService(kServiceId);
  BLECharacteristic* rx = service->createCharacteristic(kWriteId, BLECharacteristic::PROPERTY_WRITE);
  rx->setAccessPermissions(ESP_GATT_PERM_WRITE_ENC_MITM);
  rx->setCallbacks(new PhoneWrites());
  phoneTx = service->createCharacteristic(kNotifyId, BLECharacteristic::PROPERTY_NOTIFY);
  phoneTx->addDescriptor(new BLE2902());
  statusQueue = xQueueCreate(1, sizeof(Notification));
  if (!statusQueue) {
    Serial.println("Phone status queue unavailable. USB controls available.");
    return;
  }
  if (xTaskCreate(notifyWorker, "chair-status", 4096, nullptr, 1, nullptr) != pdPASS) {
    vQueueDelete(statusQueue);
    statusQueue = nullptr;
    Serial.println("Phone notification task unavailable. USB controls available.");
    return;
  }
  service->start();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(kServiceId);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("SharkChair pairing code: %06lu\n", static_cast<unsigned long>(pairingPasskey));
}
}  // namespace

void setup() {
  pinMode(kWakeRelay, OUTPUT);
  digitalWrite(kWakeRelay, LOW);
  pinMode(kDriverEnable, OUTPUT);
  digitalWrite(kDriverEnable, LOW);
  pinMode(kReceiverDisable, OUTPUT);
  digitalWrite(kReceiverDisable, HIGH);
  Serial.begin(921600);
  if (!sensorLimitsEnabled) Serial.println("TEMPORARY TEST: ultrasonic slowdown and stops DISABLED.");
  pinMode(kJoystickX, INPUT);
  pinMode(kJoystickY, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(kJoystickX, ADC_11db);
  analogSetPinAttenuation(kJoystickY, ADC_11db);
  calibrateJoystick();
  Serial1.setRxBufferSize(256);
  Serial1.begin(9600, SERIAL_8N1, kSensorRx, kSensorUnusedTx);
  Serial1.setRxFIFOFull(1);
  Serial1.setRxTimeout(1);
  bus.begin(38400, SERIAL_8N2, kRx, kTx);
  bus.setRxFIFOFull(1);
  bus.setRxTimeout(1);
  setupPhone();
  lastSensorService = millis();
  Serial.println("Follow Me Toolcart: 3 sensors, APP/JOY/CAMERA. A/ON D/OFF N/STOP Q SENSORS JOY JOYCAL MODE APP MODE JOY MODE CAMERA SPEED 1..5.");
}

void loop() {
  serviceSensors();
  servicePhone();
  readCommands();
  serviceJoystick();
  serviceCamera();
  serviceBus();
  publishStatus();
  // Give the idle task time on a quiet bus; a poll is due every 20 ms.
  delay(1);
}
