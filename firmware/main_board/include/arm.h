#pragma once

#include <stdint.h>

#include "hal/bus_servo.h"
#include "hal/console_servo.h"
#include "hal/pwm_servo.h"
#include "hal/servo.h"
#include "meister_config.h"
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
  static constexpr int16_t kOpenTenths = config::kMaxGripper;  // 60.0 deg; ★要確認★ hardware travel
  static constexpr int16_t kCloseTenths = config::kMinGripper;

  explicit Gripper(hal::IServoChannel& servo) : servo_(servo) {}

  void setCommand(proto::GripperCommand cmd);
  void setAngleTenths(int16_t tenths);

 private:
  hal::IServoChannel& servo_;
};

class Arm {
 public:
  Arm();

  bool begin();
  void setAngles(const int16_t (&angles)[proto::kNumArmServos]);
  void setGripperCommand(proto::GripperCommand cmd);
  void setGripperAngle(int16_t angleTenths);
  void disableTorque();
  bool enableTorqueAtPresentPos();
  void holdSafeState();
  // Poll one STS3235 arm axis per call (round-robin) to avoid stalling the 100 Hz loop.
  // Returns true once at least one bus axis has been read; open-loop/stale axes report -1.
  // outTelemetry/outTelemetryId are populated only when this call read a fresh telemetry frame.
  bool pollAngleFeedback(int16_t (&outTenths)[proto::kNumArmServos],
                         hal::StsTelemetry* outTelemetry = nullptr,
                         uint8_t* outTelemetryId = nullptr);

 private:
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  // J2 (shoulder pitch) uses DS 150 kg PWM; J1 (yaw), J3 (elbow), J4 (wrist) & gripper use STS3235 bus.
  hal::PwmServoChannel shoulderPwmServo_;
  hal::BusServoChannel armBusServos_[3];
  hal::BusServoChannel gripperBusChannel_;
  hal::IServoChannel* armChannels_[proto::kNumArmServos];
  int16_t lastFeedbackTenths_[proto::kNumArmServos] = {-1, -1, -1, -1};
  uint32_t lastFeedbackMs_[proto::kNumArmServos] = {0, 0, 0, 0};
  uint8_t feedbackPollIdx_ = 0;
  uint8_t feedbackConsecFail_[3] = {0, 0, 0};
  uint8_t feedbackBackoffTicks_[3] = {0, 0, 0};
  bool hasAnyFeedback_ = false;
#else
  ArmServoImpl armServos_[proto::kNumArmServos];
  // Declared before gripper_ so the channel outlives and initializes before gripper_.
  GripperServoImpl gripperServoChannel_;
#endif
  Gripper gripper_;
};

}  // namespace meister
