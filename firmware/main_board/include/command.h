#pragma once

#include <stdint.h>

#include "hal/generated_config.h"

namespace meister {

// vx, vy in mm/s; wz in 0.1 deg/s.
struct TwistCommand {
  int16_t vx = 0;
  int16_t vy = 0;
  int16_t wz = 0;

  static constexpr int16_t kMinValue = -30000;
  static constexpr int16_t kMaxValue = 30000;
};

struct WheelCommand {
  int16_t velocity = 0;   // per mille (-1000..1000)
  int16_t steering = 0;   // 0.1 deg (-900..900)
  bool steerable = true;
};

struct RockerCommand {
  // Four physical servos receive mirrored front/rear group setpoints (★要確認★ left/right coupling).
  int16_t angle[config::kNumRockerAxes] = {0, 0, 0, 0};  // 0.1 deg
};

// 4-axis arm (0.1 deg: yaw, shoulder_pitch, elbow, wrist) + separate gripper.
struct ArmCommand {
  int16_t yaw = 0;
  int16_t shoulder_pitch = 0;
  int16_t elbow = 0;
  int16_t wrist = 0;
  int16_t gripper = 0;
  bool valid = false;
};

static constexpr uint8_t kArmAxisCount = config::kNumArmServos;

struct RobotCommand {
  TwistCommand base;
  WheelCommand wheels[config::kNumDriveMotors];
  RockerCommand rocker;
  ArmCommand arm;
};

// Clamp to bounds rather than zeroing out-of-range commands (which looks like a stop).
inline int16_t Clamp(int16_t v, int16_t lo, int16_t hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline TwistCommand ClampTwist(const TwistCommand& t) {
  return TwistCommand{
      Clamp(t.vx, TwistCommand::kMinValue, TwistCommand::kMaxValue),
      Clamp(t.vy, TwistCommand::kMinValue, TwistCommand::kMaxValue),
      Clamp(t.wz, TwistCommand::kMinValue, TwistCommand::kMaxValue),
  };
}

inline ArmCommand ClampArm(const ArmCommand& a) {
  ArmCommand out = a;
  out.yaw = Clamp(a.yaw, config::kMinJoint, config::kMaxJoint);
  out.shoulder_pitch = Clamp(a.shoulder_pitch, config::kMinShoulder, config::kMaxShoulder);
  out.elbow = Clamp(a.elbow, config::kMinJoint, config::kMaxJoint);
  out.wrist = Clamp(a.wrist, config::kMinJoint, config::kMaxJoint);
  out.gripper = Clamp(a.gripper, config::kMinGripper, config::kMaxGripper);
  return out;
}

inline RobotCommand ClampCommand(const RobotCommand& c) {
  RobotCommand out = c;
  out.base = ClampTwist(c.base);
  for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
    out.wheels[i].velocity = Clamp(c.wheels[i].velocity, config::kMinVelocity, config::kMaxVelocity);
    out.wheels[i].steering = Clamp(c.wheels[i].steering, config::kMinSteering, config::kMaxSteering);
  }
  for (uint8_t i = 0; i < config::kNumRockerAxes; ++i) {
    out.rocker.angle[i] = Clamp(c.rocker.angle[i], config::kMinRocker, config::kMaxRocker);
  }
  out.arm = ClampArm(c.arm);
  return out;
}

// 6-wheel rocker-bogie has no lateral DOF; callers reject vy != 0 explicitly.
inline bool SupportsLateralMotion() { return false; }

}  // namespace meister
