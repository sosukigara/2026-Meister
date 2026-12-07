#pragma once

#include <stdint.h>

#include "hal/console_servo.h"
#include "hal/pwm_servo.h"
#include "hal/servo.h"
#include "meister_protocol.h"

namespace meister {

#if defined(MSTE_SERVO_DRIVER_DEBUG)
using ArmServoImpl = hal::ConsoleServoChannel;
using GripperServoImpl = hal::ConsoleServoChannel;
#else
using ArmServoImpl = hal::PwmServoChannel;
using GripperServoImpl = hal::PwmServoChannel;
#endif

class Gripper {
 public:
  static constexpr int16_t kOpenTenths = 100;  // 10.0 deg; TODO: tune on hardware
  static constexpr int16_t kCloseTenths = 0;   // 0.0 deg

  explicit Gripper(hal::IServoChannel& servo) : servo_(servo) {}

  void setCommand(proto::GripperCommand cmd);

 private:
  hal::IServoChannel& servo_;
};

class Arm {
 public:
  Arm();

  bool begin();
  void setAngles(const int16_t (&angles)[proto::kNumArmServos]);
  void setGripperCommand(proto::GripperCommand cmd);

 private:
  ArmServoImpl armServos_[proto::kNumArmServos];
  // Declared before gripper_ so the channel outlives and initializes before gripper_.
  GripperServoImpl gripperServoChannel_;
  Gripper gripper_;
};

}  // namespace meister
