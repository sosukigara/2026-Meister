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

void Feedback::sendHealth(uint8_t id, uint16_t posSteps, int16_t speedRaw, int16_t loadRaw,
                          uint8_t voltDv, uint8_t tempC, uint8_t status) {
  (void)speedRaw;
  int16_t posTenths = -10000;
  if (id >= 1 && id <= config::kBusSteeringCount) {
    posTenths = feetech::CenteredStepsToTenthsUnwrapped(
        posSteps, steerTenths_[id - 1], proto::kMinSteering, proto::kMaxSteering);
    steerTenths_[id - 1] = posTenths;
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
  hal::StsTelemetry t;
  const uint8_t steerId = nextSteerId_;
  nextSteerId_ = (nextSteerId_ >= config::kBusSteeringCount) ? 1 : (nextSteerId_ + 1);
  if (bus.readServoTelemetry(steerId, &t, config::kBusRespTimeoutUs)) {
    sendHealth(steerId, t.position_steps, t.speed_raw, t.load_raw, t.voltage_dv,
               t.temperature_c, t.status);
  }
  const uint8_t otherId = nextOtherId_;
  nextOtherId_ = (nextOtherId_ >= 8) ? 5 : (nextOtherId_ + 1);
  if (otherId >= 5 && bus.readServoTelemetry(otherId, &t, config::kBusRespTimeoutUs)) {
    sendHealth(otherId, t.position_steps, t.speed_raw, t.load_raw, t.voltage_dv,
               t.temperature_c, t.status);
  }
  // Steering feedback frame at 25 Hz (every 4th 100 Hz feedback tick).
  if (++steerFrameDiv_ >= 4) {
    steerFrameDiv_ = 0;
    int16_t out[proto::kNumSteeringServos];
    for (size_t i = 0; i < proto::kNumSteeringServos; ++i) {
      out[i] = steerTenths_[i];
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
    if (arm->pollAngleFeedback(armTenths)) {
      const size_t armBytes = proto::EncodeArmFeedback(buf, sizeof(buf), txSeq_++, armTenths);
      if (armBytes > 0) {
        hal::proto_uart::write(buf, armBytes);
      }
    }
  }
  pollBusTelemetry();
}

}  // namespace meister

#endif  // ARDUINO
