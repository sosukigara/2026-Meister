#pragma once

#include <stddef.h>
#include <stdint.h>

#include "command.h"
#include "hal/generated_config.h"

namespace meister {
namespace kin {

// Body frame: origin at chassis center, +x forward, +y left.
struct WheelGeometry {
  float x = 0.0f;  // m
  float y = 0.0f;  // m
  bool steerable = true;
  uint8_t rocker_group = 0;
};

struct RobotGeometry {
  float wheel_radius = 0.0f;  // m
  WheelGeometry wheels[config::kNumDriveMotors];
};

struct RockerPosition {
  int16_t servo_angle[2] = {0, 0};  // 0.1 deg (front, rear)
  // Per-row steering allowance mask (ANDed with WheelGeometry::steerable).
  // Defaults to true so rows only need to clear wheels locked by that rocker pose.
  bool steerable[config::kNumDriveMotors] = {};
  const char* name = "";

  RockerPosition() {
    for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
      steerable[i] = true;
    }
  }
};

struct DriveSetpoint {
  int16_t wheel_velocity[config::kNumDriveMotors] = {};  // per mille
  int16_t wheel_steering[config::kNumDriveMotors] = {};  // 0.1 deg
  int16_t rocker_angle[config::kNumRockerAxes] = {};  // Physical outputs; front/rear pairs mirrored
  int8_t rocker_row = -1;                                // -1 = no solution
};

enum class SolveStatus : uint8_t {
  kOk = 0,
  kLateralUnsupported,  // vy != 0
  kNoSolution,
  kGeometryNotFilled,
};

// Rejects vy != 0 with kLateralUnsupported rather than silently dropping lateral velocity.
SolveStatus Solve(const TwistCommand& twist, const RobotGeometry& geo,
                  const RockerPosition* table, size_t table_size,
                  DriveSetpoint* out);

// Exposed for host unit tests using synthetic geometry.
SolveStatus SolveWithGeometry(const TwistCommand& twist, const RobotGeometry& geo,
                              const RockerPosition* table, size_t table_size,
                              DriveSetpoint* out, bool geometry_filled);

float MaxLinearMmPerSec();

// Inverse kinematics for slip detection and host odometry cross-checks only.
SolveStatus SolveInverse(const int16_t* wheel_velocity,
                         const int16_t* wheel_steering, size_t count,
                         const RobotGeometry& geo, TwistCommand* out);

SolveStatus SolveInverseWithGeometry(const int16_t* wheel_velocity,
                                     const int16_t* wheel_steering, size_t count,
                                     const RobotGeometry& geo, TwistCommand* out,
                                     bool geometry_filled);

bool TwistIsSupported(const TwistCommand& twist);

}  // namespace kin
}  // namespace meister
