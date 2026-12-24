#ifdef ARDUINO

#include "feedback.h"

#include <Arduino.h>

#include "arm.h"
#include "hal/bus_servo.h"
#include "hal/feetech_sts_registers.h"
#include "hal/proto_uart.h"
#include "meister_config.h"
#include "meister_protocol.h"

namespace meister {
namespace {

struct HealthAxisSpec {
  int16_t min_tenths;
  int16_t max_tenths;
  int8_t direction;
  int16_t offset_steps;
};

bool LookupHealthAxis(uint8_t id, HealthAxisSpec* out) {
  if (out == nullptr) {
    return false;
  }
  for (size_t i = 0; i < config::kBusSteeringCount; ++i) {
    if (id == config::kBusSteeringIds[i]) {
      out->min_tenths = proto::kMinSteering;
      out->max_tenths = proto::kMaxSteering;
      out->direction = config::kBusSteeringDirection[i];
      out->offset_steps = config::kBusSteeringOffsetSteps[i];
      return true;
    }
  }
  for (size_t i = 0; i < config::kPlannedArmBusCount; ++i) {
    if (id == config::kBusArmIds[i]) {
      out->min_tenths = proto::kMinArmAngle;
      out->max_tenths = proto::kMaxArmAngle;
      out->direction = config::kBusArmDirection[i];
      out->offset_steps = config::kBusArmOffsetSteps[i];
      return true;
    }
  }
  if (id == config::kBusGripperId) {
    out->min_tenths = Gripper::kCloseTenths;
    out->max_tenths = Gripper::kOpenTenths;
    out->direction = config::kBusGripperDirection;
    out->offset_steps = config::kBusGripperOffsetSteps;
    return true;
  }
  return false;
}

constexpr uint8_t kHealthPollIds[config::kBusSteeringCount + 1] = {
    config::kBusSteeringIds[0], config::kBusSteeringIds[1], config::kBusSteeringIds[2],
    config::kBusSteeringIds[3], config::kBusGripperId};
constexpr uint32_t kSteerFeedbackStaleMs = 1000;

}  // namespace

void Feedback::sendHealth(uint8_t id, uint16_t posSteps, int16_t speedRaw, int16_t loadRaw,
                          uint8_t voltDv, uint8_t tempC, uint8_t status) {
  (void)speedRaw;
  int16_t posTenths = -10000;
  HealthAxisSpec spec{};
  if (id <= kMaxHealthId && LookupHealthAxis(id, &spec)) {
    posTenths = feetech::CenteredStepsToTenthsUnwrapped(
        posSteps, healthTenths_[id], spec.min_tenths, spec.max_tenths,
        spec.direction, spec.offset_steps);
    healthTenths_[id] = posTenths;
    lastHealthMs_[id] = millis();
    hasHealth_[id] = true;
  }
  // FEETECH Present Load: bit10 = direction, lower 10 bits = 0..1000 (0.1%). ★要確認★
  const int16_t magnitude = static_cast<int16_t>(loadRaw & 0x03FF);
  const int16_t loadPermille = (loadRaw & 0x0400) ? -magnitude : magnitude;
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeServoHealth(buf, sizeof(buf), txSeq_++, id, posTenths,
                                            loadPermille, voltDv, tempC, status);
  if (n > 0) {
    hal::proto_uart::write(buf, n);
  }
}

void Feedback::pollBusTelemetry() {
#if MSTE_ENABLE_BUS_SERVO
  auto& bus = hal::defaultStsBus();
  if (!bus.isReady()) {
    return;
  }
  // One bus ID per tick, round-robin over steering 1..4 + gripper 8. Arm IDs 5..7 are
  // polled exactly once by Arm::pollAngleFeedback() (no duplicate polling in one tick).
  const uint8_t id = kHealthPollIds[nextHealthPollIdx_ % (config::kBusSteeringCount + 1)];
  nextHealthPollIdx_ =
      static_cast<uint8_t>((nextHealthPollIdx_ + 1U) % (config::kBusSteeringCount + 1));
  hal::StsTelemetry t;
  if (bus.readServoTelemetry(id, &t, config::kBusRespTimeoutUs)) {
    sendHealth(id, t.position_steps, t.speed_raw, t.load_raw, t.voltage_dv,
               t.temperature_c, t.status);
  }
  // Steering feedback frame at 25 Hz (every 4th 100 Hz feedback tick); stale values expire.
  if (++steerFrameDiv_ >= 4) {
    steerFrameDiv_ = 0;
    const uint32_t now = millis();
    int16_t out[proto::kNumSteeringServos];
    for (size_t i = 0; i < proto::kNumSteeringServos; ++i) {
      const uint8_t steerId = config::kBusSteeringIds[i];
      const bool fresh =
          steerId <= kMaxHealthId && hasHealth_[steerId] &&
          static_cast<uint32_t>(now - lastHealthMs_[steerId]) <= kSteerFeedbackStaleMs;
      out[i] = fresh ? healthTenths_[steerId] : -10000;
    }
    uint8_t buf[proto::kMaxFrameSize];
    const size_t n = proto::EncodeSteerFeedback(buf, sizeof(buf), txSeq_++, out);
    if (n > 0) {
      hal::proto_uart::write(buf, n);
    }
  }
#endif
}

void Feedback::tick(uint8_t errorFlags, Arm* arm, const FeedbackTelemetry& telemetry) {
  constexpr uint32_t kIntervalMs = config::kFeedbackIntervalMsActive;
  const uint32_t now = millis();
  if (now - lastSendMs_ < kIntervalMs) {
    return;
  }
  // Fixed-step advance avoids cumulative jitter while catching up cleanly after long stalls.
  lastSendMs_ = (now - lastSendMs_ >= kIntervalMs * 2u) ? now : (lastSendMs_ + kIntervalMs);

  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeState(
      buf, sizeof(buf), txSeq_++, telemetry.stateFlags, errorFlags, telemetry.estopReason,
      telemetry.lastRxSeq, telemetry.rxCrcErr, telemetry.busErrCnt, telemetry.uptimeMs);
  if (n > 0) {
    const size_t written = hal::proto_uart::write(buf, n);
    if (written != n) {
      MSTE_LOG("[fb] short write %u/%u\n", static_cast<unsigned>(written),
               static_cast<unsigned>(n));
    }
  }

  if (arm != nullptr) {
    int16_t armTenths[proto::kNumArmServos] = {-1, -1, -1, -1};
    hal::StsTelemetry armTelemetry;
    uint8_t armTelemetryId = 0;
    if (arm->pollAngleFeedback(armTenths, &armTelemetry, &armTelemetryId)) {
      const size_t armBytes = proto::EncodeArmFeedback(buf, sizeof(buf), txSeq_++, armTenths);
      if (armBytes > 0) {
        hal::proto_uart::write(buf, armBytes);
      }
    }
    if (armTelemetryId != 0) {
      sendHealth(armTelemetryId, armTelemetry.position_steps, armTelemetry.speed_raw,
                 armTelemetry.load_raw, armTelemetry.voltage_dv, armTelemetry.temperature_c,
                 armTelemetry.status);
    }
  }
  pollBusTelemetry();
}

}  // namespace meister

#endif  // ARDUINO
