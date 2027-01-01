// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace umeonigiri_serial_bridge {

struct OdometryConfig {
  double wheelbase_m = 0.6075;           // [m] front-to-rear steerable axle distance (meister_robot.yaml)
  double track_width_m = 0.3425;         // [m] track width (meister_robot.yaml; 0 = bicycle 4WS model)
  bool four_wheel_steering = true;       // Counter-phase front/rear 4WS (matches kinematics.cpp)
  double max_linear_vel_mps = 0.339;     // [m/s] wheel speed cap for linear vx and 4WS pivot wz clamp
  double max_steering_deg = 30.0;
  double imu_yaw_fusion_gain = 0.85;     // Legacy absolute-yaw fusion gain
  double imu_wz_fusion_gain = 0.70;      // Differential wz fusion gain
  bool imu_use_differential_yaw = false;  // Use differential wz instead of absolute yaw
  bool imu_require_gyro_calib = false;   // Require CALIB_STAT gyro bits [5:4] >= min
  uint8_t imu_min_gyro_calib = 1;
  double imu_max_jump_rad_per_s = 3.5;        // [rad/s] reject magnetic/recalib yaw jumps
  double imu_max_innovation_rad_per_s = 1.2;  // [rad/s] innovation gate vs kinematic wz
  bool use_encoder_feedback = false;          // Prefer FB_STATE wheel encoder velocities
  double encoder_units_to_mps = 0.001;        // Raw encoder unit -> m/s (mm/s -> 0.001)
  double encoder_timeout_s = 0.25;
  double cmd_timeout_s = 0.50;
  double pose_cov_xy = 0.0025;           // [m^2] longitudinal variance
  double pose_cov_xy_lateral = 0.0100;   // [m^2] lateral variance (larger than longitudinal)
  double pose_cov_yaw = 0.0015;          // [rad^2]
  // 4WS actual steering feedback WLS odometry (Track P1.1).
  bool use_steer_angle_wls = true;
  double steer_timeout_s = 0.30;
  double wheel_speed_timeout_s = 0.25;
  double steer_time_constant_s = 0.04;   // ★要確認★ STS3235 first-order steering lag
  double max_steer_rate_rad_s = 2.2;     // ★要確認★ loaded steering rate limit
  double twist_cov_vx = 0.0040;          // [(m/s)^2]
  double twist_cov_wz = 0.0010;          // [(rad/s)^2]
  double slip_wz_mismatch_rad_s = 0.35;  // [rad/s] encoder-vs-IMU yaw-rate discrepancy threshold
  double slip_wheel_spread_mps = 0.15;   // [m/s] same-side wheel velocity spread threshold
  double slip_max_cov_scale = 10.0;       // Max translational covariance inflation during wheel slip
  // Per-wheel geometry [FL, FR, ML, MR, RL, RR] from ros/config/meister_robot.yaml.
  std::array<double, 6> wheel_x_m{0.3037, 0.3037, -0.0004, -0.0004, -0.3037, -0.3037};
  std::array<double, 6> wheel_y_m{0.1713, -0.1713, 0.1713, -0.1713, 0.1713, -0.1713};
  // A wheel deviating more than this from its 4WS kinematic prediction is excluded from the
  // forward-speed mean (up to slip_max_excluded_wheels) so one spinning wheel does not skew odom.
  double slip_wheel_residual_mps = 0.20;
  int slip_max_excluded_wheels = 2;
  // Body pitch beyond this is treated as a sensor glitch; horizontal integration stays finite.
  double max_slope_pitch_rad = 0.7853981633974483;  // 45 deg
};

enum DegradedFlag : uint8_t {
  kDegradedFocTimeout = 1u << 0,
  kDegradedImuTimeout = 1u << 1,
  kDegradedSteerFeedbackMissing = 1u << 2,
  kDegradedMultiWheelSlip = 1u << 3,
};

struct OdometryState {
  double x = 0.0;     // [m] in odom frame
  double y = 0.0;     // [m] in odom frame
  double yaw = 0.0;   // [rad] in [-pi, +pi]
  double vx = 0.0;    // [m/s] in base_footprint frame
  double vy = 0.0;    // [m/s] lateral body velocity (from 4WS WLS)
  double wz = 0.0;    // [rad/s] in base_footprint frame
  double qz = 0.0;    // sin(yaw / 2)
  double qw = 1.0;    // cos(yaw / 2)
  bool using_encoder_feedback = false;
  bool using_imu_yaw = false;
  bool slip_detected = false;
  double slip_cov_scale = 1.0;
  uint32_t imu_rejected_jumps = 0;
  double pitch_rad = 0.0;
  double gyro_bias_rad_s = 0.0;
  int wheel_outliers = 0;
  bool using_steer_feedback = false;
  uint8_t degraded_flags = 0;
};

inline double ComputeMaxKappa(const OdometryConfig& cfg) noexcept {
  if (!std::isfinite(cfg.max_steering_deg) || cfg.max_steering_deg <= 0.0) {
    return 0.0;
  }
  const double tan_max = std::tan(std::min(cfg.max_steering_deg, 85.0) * (M_PI / 180.0));
  if (tan_max <= 1e-6) {
    return 0.0;
  }
  if (!std::isfinite(cfg.wheelbase_m)) {
    return 0.0;
  }
  const double L = std::max(cfg.wheelbase_m, 1e-3);
  if (!cfg.four_wheel_steering) {
    return tan_max / L;
  }
  // Counter-phase 4WS ICR limit matching TwistToSixWheelActuators in kinematics.cpp.
  const double half_l = 0.5 * L;
  const double track_w = std::isfinite(cfg.track_width_m) ? cfg.track_width_m : 0.0;
  const double half_w = 0.5 * std::max(track_w, 0.0);
  const double min_r = std::max(half_w + 0.05, half_w + half_l / tan_max);
  return 1.0 / std::max(min_r, 1e-3);
}

inline double ComputeMaxPivotWz(const OdometryConfig& cfg) noexcept {
  if (!cfg.four_wheel_steering || !std::isfinite(cfg.max_linear_vel_mps) ||
      cfg.max_linear_vel_mps <= 0.0 || !std::isfinite(cfg.wheelbase_m)) {
    return 0.0;
  }
  const double half_l = 0.5 * std::max(cfg.wheelbase_m, 1e-3);
  const double track_w = std::isfinite(cfg.track_width_m) ? cfg.track_width_m : 0.0;
  const double half_w = 0.5 * std::max(track_w, 0.0);
  const double corner_r = std::hypot(half_l, half_w);
  return (corner_r > 1e-6) ? (cfg.max_linear_vel_mps / corner_r) : 0.0;
}

inline double WrapAngle(double rad) noexcept {
  return std::remainder(rad, 2.0 * M_PI);
}

}  // namespace umeonigiri_serial_bridge
