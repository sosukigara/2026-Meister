#ifdef ARDUINO

#include "arm.h"

#include <Arduino.h>

#include "meister_config.h"

namespace meister {

void Gripper::setAngleTenths(int16_t tenths) {
  servo_.setAngleTenths(tenths);
}

void Gripper::setCommand(proto::GripperCommand cmd) {
  switch (cmd) {
    case proto::kGripperOpen:
      servo_.setAngleTenths(kOpenTenths);
      break;
    case proto::kGripperClose:
      servo_.setAngleTenths(kCloseTenths);
      break;
    case proto::kGripperStop:
    default:
      break;
  }
}

#if defined(MSTE_SERVO_DRIVER_DEBUG)
Arm::Arm()
    : armServos_{ArmServoImpl(config::kArmPinsActive[0], proto::kMinArmAngle, proto::kMaxArmAngle),
                 ArmServoImpl(config::kArmPinsActive[1], proto::kMinArmAngle, proto::kMaxArmAngle),
                 ArmServoImpl(config::kArmPinsActive[2], proto::kMinArmAngle, proto::kMaxArmAngle),
                 ArmServoImpl(config::kArmPinsActive[3], proto::kMinArmAngle, proto::kMaxArmAngle)},
      gripperServoChannel_(config::kGripperPinActive, Gripper::kCloseTenths, Gripper::kOpenTenths),
      gripper_(gripperServoChannel_) {}
#elif MSTE_ENABLE_BUS_SERVO
Arm::Arm()
    : shoulderPwmServo_(config::kArmPinsActive[1], proto::kMinShoulder, proto::kMaxShoulder,
                        static_cast<uint16_t>(config::kServoMinPulseUs),
                        static_cast<uint16_t>(config::kServoMaxPulseUs),
                        config::kServoFreqHz,
                        static_cast<uint8_t>(config::kServoResolution)),
      armBusServos_{
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusArmIds[0],
                               proto::kMinArmAngle, proto::kMaxArmAngle,
                               config::kBusArmDirection[0], config::kBusArmOffsetSteps[0],
                               hal::kBusArmOperatingProfile),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusArmIds[1],
                               proto::kMinArmAngle, proto::kMaxArmAngle,
                               config::kBusArmDirection[1], config::kBusArmOffsetSteps[1],
                               hal::kBusArmOperatingProfile),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusArmIds[2],
                               proto::kMinArmAngle, proto::kMaxArmAngle,
                               config::kBusArmDirection[2], config::kBusArmOffsetSteps[2],
                               hal::kBusArmOperatingProfile),
      },
      gripperBusChannel_(hal::defaultStsBus(), config::kBusGripperId,
                         Gripper::kCloseTenths, Gripper::kOpenTenths,
                         config::kBusGripperDirection, config::kBusGripperOffsetSteps,
                         hal::kBusGripperOperatingProfile),
      armChannels_{&armBusServos_[0], &shoulderPwmServo_, &armBusServos_[1], &armBusServos_[2]},
      gripper_(gripperBusChannel_) {}
#else
Arm::Arm()
    : armServos_{ArmServoImpl(config::kArmPinsActive[0], proto::kMinArmAngle, proto::kMaxArmAngle,
                              static_cast<uint16_t>(config::kServoMinPulseUs),
                              static_cast<uint16_t>(config::kServoMaxPulseUs),
                              config::kServoFreqHz,
                              static_cast<uint8_t>(config::kServoResolution)),
                 ArmServoImpl(config::kArmPinsActive[1], proto::kMinArmAngle, proto::kMaxArmAngle,
                              static_cast<uint16_t>(config::kServoMinPulseUs),
                              static_cast<uint16_t>(config::kServoMaxPulseUs),
                              config::kServoFreqHz,
                              static_cast<uint8_t>(config::kServoResolution)),
                 ArmServoImpl(config::kArmPinsActive[2], proto::kMinArmAngle, proto::kMaxArmAngle,
                              static_cast<uint16_t>(config::kServoMinPulseUs),
                              static_cast<uint16_t>(config::kServoMaxPulseUs),
                              config::kServoFreqHz,
                              static_cast<uint8_t>(config::kServoResolution)),
                 ArmServoImpl(config::kArmPinsActive[3], proto::kMinArmAngle, proto::kMaxArmAngle,
                              static_cast<uint16_t>(config::kServoMinPulseUs),
                              static_cast<uint16_t>(config::kServoMaxPulseUs),
                              config::kServoFreqHz,
                              static_cast<uint8_t>(config::kServoResolution))},
      gripperServoChannel_(config::kGripperPinActive, Gripper::kCloseTenths, Gripper::kOpenTenths,
                           static_cast<uint16_t>(config::kServoMinPulseUs),
                           static_cast<uint16_t>(config::kServoMaxPulseUs),
                           config::kServoFreqHz,
                           static_cast<uint8_t>(config::kServoResolution)),
      gripper_(gripperServoChannel_) {}
#endif

bool Arm::begin() {
  bool ok = true;
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  if (!hal::defaultStsBus().begin(config::kBusBaudActive, config::kBusRxPinActive,
                                  config::kBusTxPinActive, config::kBusDirPinActive,
                                  config::kBusInterFrameGapUsActive)) {
    ok = false;
  }
  for (auto* ch : armChannels_) {
    if (!ch->begin()) {
      ok = false;
    }
  }
  if (!gripperBusChannel_.begin()) {
    ok = false;
  }
  // Keep gripper at its latched present position on boot so a reset while holding an object never crushes/drops it.
#else
  for (auto& s : armServos_) {
    if (!s.begin()) {
      ok = false;
    }
  }
  if (!gripperServoChannel_.begin()) {
    ok = false;
  } else {
    // Move to closed position rather than leaving at midpoint.
    gripper_.setCommand(proto::kGripperClose);
  }
#endif
  return ok;
}

void Arm::setAngles(const int16_t (&angles)[proto::kNumArmServos]) {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  // Batch J1/J3/J4 into a single SYNC_WRITE frame to cut bus airtime and avoid half-duplex reply collisions.
  shoulderPwmServo_.setAngleTenths(angles[1]);
  constexpr size_t kArmBusFrameIndex[config::kPlannedArmBusCount] = {0, 2, 3};
  uint8_t ids[config::kPlannedArmBusCount];
  uint16_t steps[config::kPlannedArmBusCount];
  size_t readyCount = 0;
  for (size_t i = 0; i < config::kPlannedArmBusCount; ++i) {
    if (!armBusServos_[i].ensureReady()) {
      continue;
    }
    ids[readyCount] = armBusServos_[i].id();
    steps[readyCount] = armBusServos_[i].angleToSteps(angles[kArmBusFrameIndex[i]]);
    ++readyCount;
  }
  if (readyCount > 0) {
    hal::defaultStsBus().syncWriteGoalPos(ids, steps, readyCount);
  }
#else
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    armServos_[i].setAngleTenths(angles[i]);
  }
#endif
}

void Arm::setGripperAngle(int16_t angleTenths) {
  const int16_t clamped = angleTenths < Gripper::kCloseTenths
                              ? Gripper::kCloseTenths
                              : (angleTenths > Gripper::kOpenTenths ? Gripper::kOpenTenths
                                                                    : angleTenths);
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  if (gripperBusChannel_.ensureReady()) {
    gripperBusChannel_.setAngleTenths(clamped);
  }
#else
  gripperServoChannel_.setAngleTenths(clamped);
#endif
}

void Arm::setGripperCommand(proto::GripperCommand cmd) {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  if (cmd == proto::kGripperStop) {
    if (gripperBusChannel_.ensureReady()) {
      gripperBusChannel_.holdPresentPosition(config::kBusRespTimeoutUs);
    }
    return;
  }
#endif
  gripper_.setCommand(cmd);
}

void Arm::disableTorque() {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  // Broadcast torque OFF to every bus servo twice (single frame can be lost on half-duplex).
  for (uint8_t attempt = 0; attempt < 2; ++attempt) {
    hal::defaultStsBus().writeTorqueEnableBroadcast(false);
  }
  shoulderPwmServo_.disable();
#elif !defined(MSTE_SERVO_DRIVER_DEBUG)
  for (auto& s : armServos_) {
    s.disable();
  }
  gripperServoChannel_.disable();
#endif
}

bool Arm::enableTorqueAtPresentPos() {
  bool allOk = true;
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  for (auto& s : armBusServos_) {
    if (!s.enableTorqueAtPresentPos(config::kBusRespTimeoutUs)) {
      allOk = false;
    }
  }
  if (!gripperBusChannel_.enableTorqueAtPresentPos(config::kBusRespTimeoutUs)) {
    allOk = false;
  }
  if (allOk) {
    shoulderPwmServo_.resume();
  }
#elif !defined(MSTE_SERVO_DRIVER_DEBUG)
  for (auto& s : armServos_) {
    s.resume();
  }
  gripperServoChannel_.resume();
#endif
  return allOk;
}

void Arm::holdSafeState() {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  static constexpr uint8_t kJointIdxForBus[3] = {0, 2, 3};
  static constexpr uint32_t kFeedbackStaleMs = 1000;
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 3; ++i) {
    if (armBusServos_[i].holdPresentPosition(config::kBusRespTimeoutUs)) continue;
    const uint8_t joint = kJointIdxForBus[i];
    const bool fresh = lastFeedbackMs_[joint] != 0 &&
        static_cast<uint32_t>(now - lastFeedbackMs_[joint]) <= kFeedbackStaleMs;
    if (fresh && lastFeedbackTenths_[joint] >= 0) {
      armBusServos_[i].setAngleTenths(lastFeedbackTenths_[joint]);
    } else {
      MSTE_LOG("[failsafe] stale arm feedback; keeping torque id=%u\n",
               static_cast<unsigned>(armBusServos_[i].id()));
    }
  }
#endif
}

bool Arm::pollAngleFeedback(int16_t (&outTenths)[proto::kNumArmServos],
                            hal::StsTelemetry* outTelemetry, uint8_t* outTelemetryId) {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  static constexpr uint8_t kJointIdxForBus[3] = {0, 2, 3};  // J1, J3, J4 (J2 is open-loop PWM)
  static constexpr uint8_t kBackoffThreshold = 3;
  static constexpr uint8_t kBackoffTicks = 20;  // ~200 ms at 100 Hz
  static constexpr uint32_t kFeedbackStaleMs = 1000;
  if (outTelemetryId != nullptr) {
    *outTelemetryId = 0;
  }

  const uint8_t busIdx = feedbackPollIdx_;
  feedbackPollIdx_ = static_cast<uint8_t>((feedbackPollIdx_ + 1U) % 3U);

  if (feedbackBackoffTicks_[busIdx] > 0) {
    --feedbackBackoffTicks_[busIdx];
  } else if (armBusServos_[busIdx].isReady()) {
    int16_t tenths = -1;
    hal::StsTelemetry telemetry;
    if (armBusServos_[busIdx].readTelemetryAndAngleTenths(&telemetry, &tenths,
                                                          config::kBusRespTimeoutUs)) {
      lastFeedbackTenths_[kJointIdxForBus[busIdx]] = tenths;
      lastFeedbackMs_[kJointIdxForBus[busIdx]] = millis();
      feedbackConsecFail_[busIdx] = 0;
      hasAnyFeedback_ = true;
      if (outTelemetry != nullptr) {
        *outTelemetry = telemetry;
      }
      if (outTelemetryId != nullptr) {
        *outTelemetryId = armBusServos_[busIdx].id();
      }
    } else {
      if (feedbackConsecFail_[busIdx] < 255) {
        ++feedbackConsecFail_[busIdx];
      }
      if (feedbackConsecFail_[busIdx] >= kBackoffThreshold) {
        feedbackBackoffTicks_[busIdx] = kBackoffTicks;
      }
    }
  }
  if (!hasAnyFeedback_) {
    return false;
  }
  const uint32_t now = millis();
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    if (i == 1) {  // J2 shoulder is open-loop PWM
      outTenths[i] = -1;
      continue;
    }
    const bool fresh =
        lastFeedbackMs_[i] != 0 && static_cast<uint32_t>(now - lastFeedbackMs_[i]) <= kFeedbackStaleMs;
    outTenths[i] = fresh ? lastFeedbackTenths_[i] : -1;
  }
  return true;
#else
  if (outTelemetryId != nullptr) {
    *outTelemetryId = 0;
  }
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    outTenths[i] = -1;
  }
  return false;
#endif
}

}  // namespace meister

#endif  // ARDUINO
