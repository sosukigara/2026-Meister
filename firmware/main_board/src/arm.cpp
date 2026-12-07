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
  return ok;
}

void Arm::setAngles(const int16_t (&angles)[proto::kNumArmServos]) {
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    armServos_[i].setAngleTenths(angles[i]);
  }
}

void Arm::setGripperCommand(proto::GripperCommand cmd) { gripper_.setCommand(cmd); }

}  // namespace meister

#endif  // ARDUINO
