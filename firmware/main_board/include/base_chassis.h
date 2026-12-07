#pragma once

#include <stdint.h>

#include "hal/console_servo.h"
#include "hal/pwm_servo.h"
#include "meister_protocol.h"

namespace meister {

#if defined(MSTE_SERVO_DRIVER_DEBUG)
using SteerServoImpl = hal::ConsoleServoChannel;
#else
using SteerServoImpl = hal::PwmServoChannel;
#endif

class BaseChassis {
 public:
  BaseChassis();

  bool begin();
  void setSteering(const int16_t (&angles)[proto::kNumSteeringServos]);
  void neutral();

 private:
  SteerServoImpl steerServos_[proto::kNumSteeringServos];
};

}  // namespace meister
