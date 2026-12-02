#include "kinematics.h"

#include <math.h>

namespace meister {
namespace kin {
namespace {

constexpr float kMmToM = 0.001f;

constexpr float kTenthsToDeg = 0.1f;

constexpr float kDegToTenths = 10.0f;

// Wheel steering is relative to the bogie angle (e.g. 30 deg bogie -> 30 +/- 90 deg).
bool WheelWithinLimits(float heading_deg, float rocker_deg,
                        int16_t min_steer, int16_t max_steer) {
  const float relative = heading_deg - rocker_deg;
  const float lo = static_cast<float>(min_steer) * kTenthsToDeg;
  const float hi = static_cast<float>(max_steer) * kTenthsToDeg;
  return relative >= lo - 0.01f && relative <= hi + 0.01f;
}

int16_t RockerDegForGroup(const RockerPosition& row, uint8_t group) {
  if (group < 2) {
    return row.servo_angle[group];
  }
  return 0;
}

}  // namespace

bool TwistIsSupported(const TwistCommand& twist) {
  return twist.vy == 0;
}

float MaxLinearMmPerSec() { return config::kMaxLinearMmPerSec; }

SolveStatus Solve(const TwistCommand& twist, const RobotGeometry& geo,
                  const RockerPosition* table, size_t table_size,
                  DriveSetpoint* out) {
  return SolveWithGeometry(twist, geo, table, table_size, out,
                           config::kKinematicsGeometryFilled);
}

SolveStatus SolveWithGeometry(const TwistCommand& twist, const RobotGeometry& geo,
                              const RockerPosition* table, size_t table_size,
                              DriveSetpoint* out, bool geometry_filled) {
  if (out == nullptr) {
    return SolveStatus::kGeometryNotFilled;
  }
  *out = DriveSetpoint{};
  if (twist.vy != 0) {
    return SolveStatus::kLateralUnsupported;
  }
  if (!geometry_filled) {
    return SolveStatus::kGeometryNotFilled;
  }
  if (table == nullptr || table_size == 0) {
    return SolveStatus::kNoSolution;
  }

  const float vx = static_cast<float>(twist.vx) * kMmToM;  // m/s
  const float wz = static_cast<float>(twist.wz) * kTenthsToDeg * (float)M_PI / 180.0f;
  const float max_speed = config::kMaxLinearMmPerSec * kMmToM;
  if (max_speed <= 0.0f) {
    return SolveStatus::kNoSolution;
  }

  // Table rows are ordered by priority; pick the first feasible row.
  for (size_t r = 0; r < table_size; ++r) {
    const RockerPosition& row = table[r];
    bool feasible = true;
    float speed[config::kNumDriveMotors] = {};
    float heading[config::kNumDriveMotors] = {};

    for (uint8_t i = 0; i < config::kNumDriveMotors && feasible; ++i) {
      const WheelGeometry& w = geo.wheels[i];
      const float vix = vx - wz * w.y;
      const float viy = wz * w.x;
      const float rocker =
          static_cast<float>(RockerDegForGroup(row, w.rocker_group)) * kTenthsToDeg;

      if (w.steerable) {
        heading[i] = atan2f(viy, vix) * 180.0f / (float)M_PI;
        speed[i] = sqrtf(vix * vix + viy * viy);
        if (!WheelWithinLimits(heading[i], rocker, config::kMinSteering,
                               config::kMaxSteering)) {
          feasible = false;
        }
      } else {
        // Non-steerable wheels project onto the fixed bogie heading.
        const float rad = rocker * (float)M_PI / 180.0f;
        heading[i] = rocker;
        speed[i] = vix * cosf(rad) + viy * sinf(rad);
      }
    }
    if (!feasible) {
      continue;
    }

    for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
      float permille = speed[i] / max_speed * 1000.0f;
      if (permille > 1000.0f) {
        permille = 1000.0f;
      }
      if (permille < -1000.0f) {
        permille = -1000.0f;
      }
      out->wheel_velocity[i] = static_cast<int16_t>(permille >= 0 ? permille + 0.5f
                                                                  : permille - 0.5f);
      float rel = heading[i] - static_cast<float>(RockerDegForGroup(row, geo.wheels[i].rocker_group)) * kTenthsToDeg;
      out->wheel_steering[i] =
          static_cast<int16_t>(rel * kDegToTenths >= 0 ? rel * kDegToTenths + 0.5f
                                                      : rel * kDegToTenths - 0.5f);
    }
    out->rocker_angle[0] = row.servo_angle[0];
    out->rocker_angle[1] = row.servo_angle[1];
    out->rocker_row = static_cast<int8_t>(r);
    return SolveStatus::kOk;
  }

  out->rocker_row = -1;
  return SolveStatus::kNoSolution;
}

SolveStatus SolveInverse(const int16_t* wheel_velocity,
                         const int16_t* wheel_steering, size_t count,
                         const RobotGeometry& geo, TwistCommand* out) {
  return SolveInverseWithGeometry(wheel_velocity, wheel_steering, count, geo,
                                  out, config::kKinematicsGeometryFilled);
}

SolveStatus SolveInverseWithGeometry(const int16_t* wheel_velocity,
                                     const int16_t* wheel_steering, size_t count,
                                     const RobotGeometry& geo, TwistCommand* out,
                                     bool geometry_filled) {
  if (out == nullptr || wheel_velocity == nullptr || wheel_steering == nullptr) {
    return SolveStatus::kGeometryNotFilled;
  }
  *out = TwistCommand{};
  if (!geometry_filled) {
    return SolveStatus::kGeometryNotFilled;
  }
  if (count != config::kNumDriveMotors) {
    return SolveStatus::kNoSolution;
  }

  float scc = 0.0f, scp = 0.0f, spp = 0.0f, scu = 0.0f, spu = 0.0f;
  for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
    const WheelGeometry& w = geo.wheels[i];
    const float theta =
        static_cast<float>(wheel_steering[i]) * kTenthsToDeg * (float)M_PI / 180.0f;
    const float c = cosf(theta);
    const float p = -w.y * c + w.x * sinf(theta);
    const float u = static_cast<float>(wheel_velocity[i]);
    scc += c * c;
    scp += c * p;
    spp += p * p;
    scu += c * u;
    spu += p * u;
  }
  const float det = scc * spp - scp * scp;
  if (fabsf(det) < 1e-6f) {
    return SolveStatus::kNoSolution;
  }
  const float vx = (scu * spp - spu * scp) / det;
  const float w = (scc * spu - scp * scu) / det;

  const float max_speed = config::kMaxLinearMmPerSec * kMmToM;
  if (max_speed <= 0.0f) {
    return SolveStatus::kNoSolution;
  }
  // Convert per-mille wheel_velocity back to mm/s and rad/s.
  const float to_mm_per_sec = config::kMaxLinearMmPerSec / 1000.0f;
  const float to_m_per_sec = max_speed * 0.001f;
  out->vx = static_cast<int16_t>(lroundf(vx * to_mm_per_sec));
  out->vy = 0;
  out->wz = static_cast<int16_t>(lroundf((w * to_m_per_sec) * (1800.0f / (float)M_PI)));
  return SolveStatus::kOk;
}

}  // namespace kin
}  // namespace meister
