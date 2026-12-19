#ifdef ARDUINO

#include "arm.h"

#include <Arduino.h>

#include "meister_config.h"

namespace meister {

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
                               proto::kMinArmAngle, proto::kMaxArmAngle),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusArmIds[1],
                               proto::kMinArmAngle, proto::kMaxArmAngle),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusArmIds[2],
                               proto::kMinArmAngle, proto::kMaxArmAngle),
      },
      gripperBusChannel_(hal::defaultStsBus(), config::kBusGripperId,
                         Gripper::kCloseTenths, Gripper::kOpenTenths),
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
  } else {
    gripper_.setCommand(proto::kGripperClose);
  }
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
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    armChannels_[i]->setAngleTenths(angles[i]);
  }
#else
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    armServos_[i].setAngleTenths(angles[i]);
  }
#endif
}

void Arm::setGripperCommand(proto::GripperCommand cmd) { gripper_.setCommand(cmd); }

bool Arm::pollAngleFeedback(int16_t (&outTenths)[proto::kNumArmServos]) {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  static constexpr uint8_t kJointIdxForBus[3] = {0, 2, 3};  // J1, J3, J4 (J2 is open-loop PWM)
  const uint8_t busIdx = feedbackPollIdx_;
  feedbackPollIdx_ = static_cast<uint8_t>((feedbackPollIdx_ + 1U) % 3U);

  int16_t tenths = -1;
  if (armBusServos_[busIdx].readAngleTenths(&tenths, config::kBusRespTimeoutUs)) {
    lastFeedbackTenths_[kJointIdxForBus[busIdx]] = tenths;
    hasAnyFeedback_ = true;
  }
  if (!hasAnyFeedback_) {
    return false;
  }
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    outTenths[i] = lastFeedbackTenths_[i];
  }
  return true;
#else
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    outTenths[i] = -1;
  }
  return false;
#endif
}

}  // namespace meister

#endif  // ARDUINO
