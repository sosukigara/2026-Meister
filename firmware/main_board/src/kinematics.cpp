#include "kinematics.h"

#include <math.h>

namespace meister {
namespace kin {
namespace {

constexpr float kMmToM = 0.001f;

constexpr float kTenthsToDeg = 0.1f;

constexpr float kDegToTenths = 10.0f;

// Wheel steering is relative to the bogie angle (e.g. 30 deg bogie -> 30 +/- 90 deg).
bool WheelWithinLimits(float relative_deg,
                       int16_t min_steer, int16_t max_steer) {
  const float lo = static_cast<float>(min_steer) * kTenthsToDeg;
  const float hi = static_cast<float>(max_steer) * kTenthsToDeg;
  return relative_deg >= lo - 0.01f && relative_deg <= hi + 0.01f;
}

int16_t RockerDegForGroup(const RockerPosition& row, uint8_t group) {
  if (group < 2) {
    return row.servo_angle[group];
  }
  return 0;
}

float NormalizeDeg180(float deg) {
  float wrapped = fmodf(deg, 360.0f);
  if (wrapped > 180.0f) {
    wrapped -= 360.0f;
  } else if (wrapped <= -180.0f) {
    wrapped += 360.0f;
  }
  return wrapped;
}

bool GeometryIsFinite(const RobotGeometry& geo) {
  for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
    if (!isfinite(geo.wheels[i].x) || !isfinite(geo.wheels[i].y)) {
      return false;
    }
  }
  return true;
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
  if (table == nullptr || table_size == 0 || !GeometryIsFinite(geo)) {
    return SolveStatus::kNoSolution;
  }

  const float vx = static_cast<float>(twist.vx) * kMmToM;  // m/s
  const float wz = static_cast<float>(twist.wz) * kTenthsToDeg * (float)M_PI / 180.0f;
  const float max_speed = config::kMaxLinearMmPerSec * kMmToM;
  if (max_speed <= 0.0f) {
    return SolveStatus::kNoSolution;
  }

  // Hoist per-wheel velocity, heading, and magnitude out of the rocker table loop.
  float vix_arr[config::kNumDriveMotors] = {};
  float viy_arr[config::kNumDriveMotors] = {};
  float base_heading[config::kNumDriveMotors] = {};
  float base_speed[config::kNumDriveMotors] = {};
  constexpr float kRadToDeg = 180.0f / (float)M_PI;
  constexpr float kDegToRad = (float)M_PI / 180.0f;
  for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
    const WheelGeometry& w = geo.wheels[i];
    vix_arr[i] = vx - wz * w.y;
    viy_arr[i] = wz * w.x;
    if (!isfinite(vix_arr[i]) || !isfinite(viy_arr[i])) {
      return SolveStatus::kNoSolution;
    }
    if (w.steerable) {
      base_heading[i] = atan2f(viy_arr[i], vix_arr[i]) * kRadToDeg;
      base_speed[i] = hypotf(vix_arr[i], viy_arr[i]);
      if (!isfinite(base_speed[i])) {
        return SolveStatus::kNoSolution;
      }
    }
  }
  const float inv_max_speed_permille = 1000.0f / max_speed;

  // Table rows are ordered by priority; pick the first feasible row.
  const size_t max_rows = table_size > 128 ? 128 : table_size;
  for (size_t r = 0; r < max_rows; ++r) {
    const RockerPosition& row = table[r];
    bool feasible = true;
    float speed[config::kNumDriveMotors] = {};
    float rel_steer[config::kNumDriveMotors] = {};

    for (uint8_t i = 0; i < config::kNumDriveMotors && feasible; ++i) {
      const WheelGeometry& w = geo.wheels[i];
      const float rocker =
          static_cast<float>(RockerDegForGroup(row, w.rocker_group)) * kTenthsToDeg;

      const bool is_steerable = w.steerable && row.steerable[i];
      if (is_steerable) {
        if (base_speed[i] == 0.0f) {
          speed[i] = 0.0f;
          rel_steer[i] = 0.0f;
        } else {
          float rel = NormalizeDeg180(base_heading[i] - rocker);
          float spd = base_speed[i];
          // Flip steering by 180 deg and reverse wheel speed for backward/spin motion.
          if (rel > 90.0f) {
            rel -= 180.0f;
            spd = -spd;
          } else if (rel < -90.0f) {
            rel += 180.0f;
            spd = -spd;
          }
          speed[i] = spd;
          rel_steer[i] = rel;
        }
        if (!WheelWithinLimits(rel_steer[i], config::kMinSteering,
                               config::kMaxSteering)) {
          feasible = false;
        }
      } else {
        // Non-steerable wheels project onto the fixed bogie heading.
        const float rad = rocker * kDegToRad;
        rel_steer[i] = 0.0f;
        speed[i] = vix_arr[i] * cosf(rad) + viy_arr[i] * sinf(rad);
      }
    }
    if (!feasible) {
      continue;
    }

    // Uniformly scale wheel velocities when any wheel exceeds 1000 per mille to preserve curvature.
    float permille_arr[config::kNumDriveMotors] = {};
    float max_abs_permille = 0.0f;
    bool permille_finite = true;
    for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
      permille_arr[i] = speed[i] * inv_max_speed_permille;
      if (!isfinite(permille_arr[i])) {
        permille_finite = false;
        break;
      }
      const float abs_p = fabsf(permille_arr[i]);
      if (abs_p > max_abs_permille) {
        max_abs_permille = abs_p;
      }
    }
    if (!permille_finite) {
      continue;
    }
    const float scale = max_abs_permille > 1000.0f ? (1000.0f / max_abs_permille) : 1.0f;

    for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
      const float permille = permille_arr[i] * scale;
      int32_t vel = static_cast<int32_t>(permille >= 0.0f ? permille + 0.5f : permille - 0.5f);
      if (vel > config::kMaxVelocity) vel = config::kMaxVelocity;
      if (vel < config::kMinVelocity) vel = config::kMinVelocity;
      out->wheel_velocity[i] = static_cast<int16_t>(vel);

      const float rel_tenths = rel_steer[i] * kDegToTenths;
      int32_t steer = static_cast<int32_t>(rel_tenths >= 0.0f ? rel_tenths + 0.5f : rel_tenths - 0.5f);
      if (steer > config::kMaxSteering) steer = config::kMaxSteering;
      if (steer < config::kMinSteering) steer = config::kMinSteering;
      out->wheel_steering[i] = static_cast<int16_t>(steer);
    }
    // The logical model has front/rear groups; duplicate each setpoint to the left/right pair.
    out->rocker_angle[0] = row.servo_angle[0];
    out->rocker_angle[1] = row.servo_angle[0];
    out->rocker_angle[2] = row.servo_angle[1];
    out->rocker_angle[3] = row.servo_angle[1];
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
  if (count != config::kNumDriveMotors || !GeometryIsFinite(geo)) {
    return SolveStatus::kNoSolution;
  }

  // Accumulate normal equations in FP64 to avoid catastrophic cancellation on ill-conditioned steers.
  double scc = 0.0, scp = 0.0, spp = 0.0, scu = 0.0, spu = 0.0;
  constexpr double kTenthsDegToRad = 0.1 * M_PI / 180.0;
  for (uint8_t i = 0; i < config::kNumDriveMotors; ++i) {
    const WheelGeometry& w = geo.wheels[i];
    const double theta = static_cast<double>(wheel_steering[i]) * kTenthsDegToRad;
    const double c = cos(theta);
    const double p = -static_cast<double>(w.y) * c + static_cast<double>(w.x) * sin(theta);
    const double u = static_cast<double>(wheel_velocity[i]);
    scc += c * c;
    scp += c * p;
    spp += p * p;
    scu += c * u;
    spu += p * u;
  }
  const double det = scc * spp - scp * scp;
  if (!isfinite(det) || !(fabs(det) >= 1e-9)) {
    return SolveStatus::kNoSolution;
  }
  const double inv_det = 1.0 / det;
  const double vx = (scu * spp - spu * scp) * inv_det;
  const double w = (scc * spu - scp * scu) * inv_det;

  const double max_speed = static_cast<double>(config::kMaxLinearMmPerSec) * 0.001;
  if (max_speed <= 0.0) {
    return SolveStatus::kNoSolution;
  }
  auto clamp_i16 = [](double val) -> int16_t {
    if (!isfinite(val)) return 0;
    if (val >= 32767.0) return 32767;
    if (val <= -32768.0) return -32768;
    const long r = lround(val);
    if (r > 32767L) return 32767;
    if (r < -32768L) return -32768;
    return static_cast<int16_t>(r);
  };
  // Convert per-mille wheel_velocity back to mm/s and tenths of deg/s.
  const double to_mm_per_sec = static_cast<double>(config::kMaxLinearMmPerSec) * 0.001;
  const double to_m_per_sec = max_speed * 0.001;
  out->vx = clamp_i16(vx * to_mm_per_sec);
  out->vy = 0;
  out->wz = clamp_i16((w * to_m_per_sec) * (1800.0 / M_PI));
  return SolveStatus::kOk;
}

}  // namespace kin
}  // namespace meister
