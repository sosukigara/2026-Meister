#include "umeonigiri_serial_bridge/kinematics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "meister_protocol.h"

namespace umeonigiri_serial_bridge {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToTenthsDeg = 1800.0 / kPi;

/// Clamp before rounding to avoid float-to-int overflow UB on extreme values; round half-to-even.
inline int RoundClamped(double v, int lo, int hi) noexcept {
  if (!std::isfinite(v)) {
    return 0;
  }
  const double clamped = std::clamp(v, static_cast<double>(lo), static_cast<double>(hi));
  return std::clamp(static_cast<int>(std::nearbyint(clamped)), lo, hi);
}

struct WheelGeom {
  double x;
  double y;
  bool steerable;
};

// Protocol v2 has 4 steering channels: [0]FL, [1]FR, [2]RL, [3]RR.
// 6-wheel drive order is [0]FL, [1]FR, [2]ML, [3]MR, [4]RL, [5]RR.
inline int SteerSlot(std::size_t wheel_index) {
  switch (wheel_index) {
    case 0: return 0;
    case 1: return 1;
    case 4: return 2;
    case 5: return 3;
    default: return -1;
  }
}

}  // namespace

ActuatorCommand TwistToActuators(double vx, double wz, const TwistKinematics& kin) {
  if (!std::isfinite(kin.wheelbase_m) || kin.wheelbase_m <= 0.0) {
    throw std::invalid_argument("wheelbase_m must be positive");
  }
  if (!std::isfinite(kin.max_linear_vel_mps) || kin.max_linear_vel_mps <= 0.0) {
    throw std::invalid_argument("max_linear_vel must be positive");
  }
  if (!std::isfinite(kin.max_steering_deg) || kin.max_steering_deg <= 0.0) {
    throw std::invalid_argument("max_steering_deg must be positive");
  }
  if (!std::isfinite(vx) || !std::isfinite(wz)) {
    return ActuatorCommand{};
  }

  const int max_steer_tenths =
      RoundClamped(kin.max_steering_deg * 10.0, 0, meister::proto::kMaxSteering);
  const double inv_max_vel_permille = 1000.0 / kin.max_linear_vel_mps;

  int vel_permille = RoundClamped(
      vx * inv_max_vel_permille, meister::proto::kMinVelocity, meister::proto::kMaxVelocity);
  if (kin.drive_invert) {
    vel_permille = -vel_permille;
  }

  int steer_tenths = 0;
  if (std::fabs(vx) >= kEpsilonVx) {
    steer_tenths = RoundClamped(
        std::atan((kin.wheelbase_m * wz) / vx) * kRadToTenthsDeg,
        -max_steer_tenths, max_steer_tenths);
  } else if (wz > 0.0) {
    steer_tenths = max_steer_tenths;
  } else if (wz < 0.0) {
    steer_tenths = -max_steer_tenths;
  }
  if (kin.steer_invert) {
    steer_tenths = -steer_tenths;
  }

  ActuatorCommand out;
  out.steering_tenths = static_cast<int16_t>(steer_tenths);
  out.velocity_permille = static_cast<int16_t>(vel_permille);
  return out;
}

SixWheelCommand TwistToSixWheelActuators(double vx, double wz, const TwistKinematics& kin) {
  if (!std::isfinite(kin.wheelbase_m) || kin.wheelbase_m <= 0.0) {
    throw std::invalid_argument("wheelbase_m must be positive");
  }
  if (!std::isfinite(kin.track_width_m) || kin.track_width_m < 0.0) {
    throw std::invalid_argument("track_width_m must be non-negative");
  }
  if (!std::isfinite(kin.max_linear_vel_mps) || kin.max_linear_vel_mps <= 0.0) {
    throw std::invalid_argument("max_linear_vel must be positive");
  }
  if (!std::isfinite(kin.max_steering_deg) || kin.max_steering_deg <= 0.0) {
    throw std::invalid_argument("max_steering_deg must be positive");
  }
  if (!std::isfinite(vx) || !std::isfinite(wz)) {
    return SixWheelCommand{};
  }

  SixWheelCommand out{};
  const int max_steer_tenths =
      RoundClamped(kin.max_steering_deg * 10.0, 0, meister::proto::kMaxSteering);
  const double inv_max_vel_permille = 1000.0 / kin.max_linear_vel_mps;
  const double half_l = 0.5 * std::max(kin.wheelbase_m, 1e-3);
  const double half_w = 0.5 * std::max(kin.track_width_m, 0.0);

  // Order: [0]FL, [1]FR, [2]ML(fixed), [3]MR(fixed), [4]RL, [5]RR
  const std::array<WheelGeom, 6> wheels = {{
      {+half_l, +half_w, true},
      {+half_l, -half_w, true},
      {0.0, +half_w, false},
      {0.0, -half_w, false},
      {-half_l, +half_w, true},
      {-half_l, -half_w, true},
  }};

  // Zero-radius in-place pivot turn (ICR at chassis center (0, 0)):
  // Front/rear steerable wheels align tangent to the turn circle while fixed center wheels
  // drive counter-rotating, enabling slip-minimized in-place rotation on 6W 4WS.
  if (std::fabs(vx) < kEpsilonVx) {
    if (std::fabs(wz) > 1e-6) {
      std::array<double, 6> wheel_v{};
      double peak_v = 0.0;
      for (std::size_t i = 0; i < 6; ++i) {
        const double x = wheels[i].x;
        const double y = wheels[i].y;
        const double r = std::hypot(x, y);
        // Base rolling speed along the wheel's forward axis for ICR=(0, 0):
        // Left wheels (y > 0) reverse for +wz (CCW); right wheels (y < 0) go forward.
        const double v_sign = (y >= 0.0) ? -1.0 : 1.0;
        double v_i = v_sign * wz * r;

        const int slot = SteerSlot(i);
        if (wheels[i].steerable && slot >= 0 && std::fabs(y) > 1e-6) {
          // Tangent angle to circle centered at (0, 0): delta = -atan(x / y).
          const double ideal_rad = -std::atan(x / y);
          const double max_rad = std::min(kin.max_steering_deg, 85.0) * kDegToRad;
          const double clamped_rad = std::clamp(ideal_rad, -max_rad, max_rad);
          // Project ideal tangent velocity onto clamped wheel heading to minimize scrubbing.
          v_i *= std::cos(ideal_rad - clamped_rad);
          int tenths = RoundClamped(
              clamped_rad * kRadToTenthsDeg, -max_steer_tenths, max_steer_tenths);
          if (kin.steer_invert) {
            tenths = -tenths;
          }
          out.steering_tenths[slot] = static_cast<int16_t>(tenths);
        } else if (slot >= 0) {
          out.steering_tenths[slot] = 0;
        }

        wheel_v[i] = v_i;
        peak_v = std::max(peak_v, std::fabs(v_i));
      }

      const double scale = (peak_v > kin.max_linear_vel_mps)
                               ? (kin.max_linear_vel_mps / peak_v)
                               : 1.0;
      const double scale_permille = scale * inv_max_vel_permille;
      for (std::size_t i = 0; i < 6 && i < kDriveChannels; ++i) {
        int permille = RoundClamped(
            wheel_v[i] * scale_permille, meister::proto::kMinVelocity,
            meister::proto::kMaxVelocity);
        if (kin.drive_invert) {
          permille = -permille;
        }
        out.velocity_permille[i] = static_cast<int16_t>(permille);
      }
    }
    return out;
  }

  // Straight motion
  if (std::fabs(wz) < 1e-6) {
    int vel = RoundClamped(
        vx * inv_max_vel_permille, meister::proto::kMinVelocity, meister::proto::kMaxVelocity);
    if (kin.drive_invert) {
      vel = -vel;
    }
    out.velocity_permille.fill(static_cast<int16_t>(vel));
    return out;
  }

  // ICR = (0, R), R = vx / wz; clamp |R| to inner-wheel steering limit so all 4WS wheels
  // and all 6 wheel speeds share one exact ICR with zero tire scrubbing.
  double R = vx / wz;
  const double tan_max = std::tan(std::min(kin.max_steering_deg, 85.0) * kDegToRad);
  const double min_r_steer = (tan_max > 1e-6) ? (half_w + half_l / tan_max) : (half_w + 0.05);
  const double min_r = std::max(half_w + 0.05, min_r_steer);
  if (std::fabs(R) < min_r) {
    R = (R >= 0.0) ? min_r : -min_r;
  }

  const double inv_abs_r = 1.0 / std::fabs(R);
  std::array<double, 6> wheel_v{};
  double peak_v = 0.0;

  for (std::size_t i = 0; i < 6; ++i) {
    const double dx = wheels[i].x;
    const double dy = R - wheels[i].y;  // Signed lateral distance from ICR to wheel

    // Front (dx > 0) and rear (dx < 0) naturally steer counter-phase with Ackermann geometry
    const int slot = SteerSlot(i);
    if (wheels[i].steerable && slot >= 0) {
      const double delta_rad = std::atan(dx / dy);
      int tenths = RoundClamped(
          delta_rad * kRadToTenthsDeg, -max_steer_tenths, max_steer_tenths);
      if (kin.steer_invert) {
        tenths = -tenths;
      }
      out.steering_tenths[slot] = static_cast<int16_t>(tenths);
    }

    // Exact rolling speed: v_i = vx * sqrt(dx^2 + dy^2) / |R|
    const double v_i = vx * (std::sqrt(dx * dx + dy * dy) * inv_abs_r);
    wheel_v[i] = v_i;
    peak_v = std::max(peak_v, std::fabs(v_i));
  }

  // Uniformly scale all 6 wheel speeds if outer wheel exceeds max_linear_vel_mps
  const double scale = (peak_v > kin.max_linear_vel_mps)
                           ? (kin.max_linear_vel_mps / peak_v)
                           : 1.0;
  const double scale_permille = scale * inv_max_vel_permille;

  for (std::size_t i = 0; i < 6 && i < kDriveChannels; ++i) {
    int permille = RoundClamped(
        wheel_v[i] * scale_permille, meister::proto::kMinVelocity, meister::proto::kMaxVelocity);
    if (kin.drive_invert) {
      permille = -permille;
    }
    out.velocity_permille[i] = static_cast<int16_t>(permille);
  }

  return out;
}

}  // namespace umeonigiri_serial_bridge
