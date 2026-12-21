// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace umeonigiri_autonomy {

struct WheelSpec {
  const char* wheel_name;
  const char* steer_name;        // nullptr for non-steerable middle wheels
  const char* steer_joint_name;  // precomputed to avoid per-callback std::string allocations
  double x;
  double y;
};

// CAD-verified 6W 4WS geometry (ros/config/meister_robot.yaml / A0000_2026マイスター_全体.STEP).
inline constexpr double kChassisWheelRadiusM = 0.090;
inline constexpr double kChassisInvWheelRadiusM = 1.0 / kChassisWheelRadiusM;
inline constexpr double kChassisMaxSteerRad = 85.0 * (M_PI / 180.0);
inline constexpr std::array<WheelSpec, 6> kChassisWheels = {{
    {"wheel_fl", "steer_fl", "steer_fl_joint",  0.3037,  0.1713},
    {"wheel_fr", "steer_fr", "steer_fr_joint",  0.3037, -0.1713},
    {"wheel_ml", nullptr,    nullptr,          -0.0004,  0.1713},
    {"wheel_mr", nullptr,    nullptr,          -0.0004, -0.1713},
    {"wheel_rl", "steer_rl", "steer_rl_joint", -0.3037,  0.1713},
    {"wheel_rr", "steer_rr", "steer_rr_joint", -0.3037, -0.1713},
}};

struct Chassis4wsKinematicsResult {
  std::array<double, 6> wheel_vel_mps{};
  std::array<double, 6> wheel_omega_rads{};
  std::array<double, 6> steer_rad{};
  bool moving{false};
};

/// Compute exact 6WD + 4WS ICR wheel speeds and steering angles with boundary hysteresis,
/// uniform speed limiting, and fork-alignment attenuation.
inline Chassis4wsKinematicsResult ComputeChassis4wsKinematics(
    double vx,
    double wz,
    double max_wheel_speed_mps,
    const std::array<double, 6>& last_steer_cmd,
    bool has_steer_fb,
    const std::array<double, 6>& actual_steer) noexcept {
  Chassis4wsKinematicsResult out;
  for (std::size_t i = 0; i < kChassisWheels.size(); ++i) {
    out.steer_rad[i] = std::isfinite(last_steer_cmd[i])
        ? std::clamp(last_steer_cmd[i], -kChassisMaxSteerRad, kChassisMaxSteerRad)
        : 0.0;
  }
  if (!std::isfinite(vx) || !std::isfinite(wz)) {
    return out;
  }
  const double safe_vmax =
      (std::isfinite(max_wheel_speed_mps) && max_wheel_speed_mps > 0.0)
          ? max_wheel_speed_mps
          : 0.396;

  out.moving = (std::abs(vx) > 1e-4) || (std::abs(wz) > 1e-4);
  if (!out.moving) {
    return out;
  }

  double max_abs_v = 0.0;
  for (std::size_t i = 0; i < kChassisWheels.size(); ++i) {
    const double v_xi = vx - wz * kChassisWheels[i].y;
    const double v_yi = wz * kChassisWheels[i].x;
    if (kChassisWheels[i].steer_name != nullptr) {
      double angle = std::atan2(v_yi, v_xi);
      double dir = 1.0;
      // Wrap into [-pi/2, pi/2] by reversing wheel spin so servos never hit +/-90 deg stops.
      if (angle > M_PI_2) {
        angle -= M_PI;
        dir = -1.0;
      } else if (angle < -M_PI_2) {
        angle += M_PI;
        dir = -1.0;
      }
      // Hysteresis near +/-pi/2 boundary to prevent 180-deg servo chattering when vx ~= 0.
      if (std::abs(std::abs(angle) - M_PI_2) < 0.08) {
        const double flipped = (angle >= 0.0) ? (angle - M_PI) : (angle + M_PI);
        const double clamped_angle = std::clamp(angle, -kChassisMaxSteerRad, kChassisMaxSteerRad);
        const double clamped_flipped = std::clamp(flipped, -kChassisMaxSteerRad, kChassisMaxSteerRad);
        if (std::abs(flipped) <= M_PI_2 + 0.08 &&
            std::abs(clamped_flipped - out.steer_rad[i]) < std::abs(clamped_angle - out.steer_rad[i])) {
          angle = flipped;
          dir = -dir;
        }
      }
      out.steer_rad[i] = std::clamp(angle, -kChassisMaxSteerRad, kChassisMaxSteerRad);
      out.wheel_vel_mps[i] = dir * std::hypot(v_xi, v_yi);
    } else {
      out.wheel_vel_mps[i] = v_xi;
    }
    max_abs_v = std::max(max_abs_v, std::abs(out.wheel_vel_mps[i]));
  }

  if (max_abs_v > safe_vmax && max_abs_v > 1e-6) {
    const double scale = safe_vmax / max_abs_v;
    for (double& v : out.wheel_vel_mps) {
      v *= scale;
    }
  }

  // Continuous cosine attenuation while 4WS forks slew across large angle changes avoids tire scrub
  // without a step discontinuity at 0.25 rad or residual creep at extreme misalignment.
  if (has_steer_fb) {
    double max_err = 0.0;
    for (std::size_t i = 0; i < kChassisWheels.size(); ++i) {
      if (kChassisWheels[i].steer_name != nullptr && std::isfinite(actual_steer[i])) {
        max_err = std::max(max_err, std::abs(out.steer_rad[i] - actual_steer[i]));
      }
    }
    if (max_err > 1e-4) {
      const double align_scale = std::clamp(std::cos(std::min(max_err, M_PI_2)), 0.0, 1.0);
      for (double& v : out.wheel_vel_mps) {
        v *= align_scale;
      }
    }
  }

  for (std::size_t i = 0; i < kChassisWheels.size(); ++i) {
    out.wheel_omega_rads[i] = out.wheel_vel_mps[i] * kChassisInvWheelRadiusM;
  }
  return out;
}

/// Detect meaningful joint position changes while guarding against NaN poisoning.
inline bool HasJointPositionChange(
    const std::vector<double>& current,
    const std::vector<double>& previous,
    double eps = 1e-4) noexcept {
  if (current.size() != previous.size()) {
    return true;
  }
  for (std::size_t i = 0; i < current.size(); ++i) {
    const bool cur_fin = std::isfinite(current[i]);
    const bool prev_fin = std::isfinite(previous[i]);
    if (!cur_fin) {
      continue;
    }
    if (!prev_fin || std::abs(current[i] - previous[i]) > eps) {
      return true;
    }
  }
  return false;
}

}  // namespace umeonigiri_autonomy
