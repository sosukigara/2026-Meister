#pragma once

#include <stdint.h>

#include "hal/bus_servo.h"
#include "hal/console_servo.h"
#include "hal/pwm_servo.h"
#include "meister_config.h"
#include "meister_protocol.h"

namespace meister {

#if defined(MSTE_SERVO_DRIVER_DEBUG)
using RockerServoImpl = hal::ConsoleServoChannel;
using SteerServoImpl = hal::ConsoleServoChannel;
#else
using RockerServoImpl = hal::PwmServoChannel;
using SteerServoImpl = hal::PwmServoChannel;
#endif

class BaseChassis {
 public:
  BaseChassis();

  bool begin();
  void setSteering(const int16_t (&angles)[proto::kNumSteeringServos]);
  void setRocker(const int16_t (&angles)[proto::kNumRockerAxes]);
  void neutral();
  void disableTorque();
  bool enableTorqueAtPresentPos();

 private:
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  // Protocol v2: 4WS steering channels are directly FL, FR, RL, RR (indices 0..3).
  static constexpr uint8_t kSteerBusFrameIndex[config::kBusSteeringCount] = {0, 1, 2, 3};
  hal::BusServoChannel steerBusServos_[config::kBusSteeringCount];
#else
  SteerServoImpl steerServos_[proto::kNumSteeringServos];
#endif
  RockerServoImpl rockerServos_[proto::kNumRockerAxes];
};

}  // namespace meister
