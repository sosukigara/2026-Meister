#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

struct OdometryConfig {
  double wheelbase_m = 0.6075;           // [m] front-to-rear steerable axle distance (meister_robot.yaml)
  double track_width_m = 0.3425;         // [m] track width (meister_robot.yaml; 0 = bicycle 4WS model)
  bool four_wheel_steering = true;       // Counter-phase front/rear 4WS (matches kinematics.cpp)
  double max_linear_vel_mps = 0.396;     // [m/s] wheel speed cap for linear vx and 4WS pivot wz clamp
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
  double pose_cov_xy = 0.0025;           // [m^2]
  double pose_cov_yaw = 0.0015;          // [rad^2]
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

struct OdometryState {
  double x = 0.0;     // [m] in odom frame
  double y = 0.0;     // [m] in odom frame
  double yaw = 0.0;   // [rad] in [-pi, +pi]
  double vx = 0.0;    // [m/s] in base_footprint frame
  double wz = 0.0;    // [rad/s] in base_footprint frame
  double qz = 0.0;    // sin(yaw / 2)
  double qw = 1.0;    // cos(yaw / 2)
  bool using_encoder_feedback = false;
  bool using_imu_yaw = false;
  bool slip_detected = false;
  double slip_cov_scale = 1.0;
  uint32_t imu_rejected_jumps = 0;
  double pitch_rad = 0.0;
  int wheel_outliers = 0;
};

class AckermannImuOdometry {
 public:
  explicit AckermannImuOdometry(const OdometryConfig& cfg = OdometryConfig{})
      : cfg_(cfg),
        max_kappa_(ComputeMaxKappa(cfg)),
        max_pivot_wz_(ComputeMaxPivotWz(cfg)) {}

  void UpdateTwistCommand(double vx, double wz, double now_s) noexcept {
    if (!std::isfinite(vx) || !std::isfinite(wz) || !std::isfinite(now_s)) {
      return;
    }
    cmd_vx_ = (cfg_.max_linear_vel_mps > 0.0 && std::isfinite(cfg_.max_linear_vel_mps))
                  ? std::clamp(vx, -cfg_.max_linear_vel_mps, +cfg_.max_linear_vel_mps)
                  : vx;
    if (std::fabs(cmd_vx_) >= 0.01) {
      const double max_wz = std::fabs(cmd_vx_) * max_kappa_;
      cmd_wz_ = std::clamp(wz, -max_wz, +max_wz);
    } else if (cfg_.four_wheel_steering) {
      // 6W 4WS (front 2 + rear 2 steered) executes zero-radius pivot turns at vx == 0.
      cmd_wz_ = (max_pivot_wz_ > 0.0) ? std::clamp(wz, -max_pivot_wz_, +max_pivot_wz_) : wz;
    } else {
      cmd_wz_ = 0.0;
    }
    last_cmd_time_s_ = now_s;
  }

  /// Update linear velocity from FB_STATE 6-wheel encoders using a slip-resistant trimmed mean.
  void UpdateWheelFeedback(const Feedback& fb, double now_s) noexcept {
    if (!cfg_.use_encoder_feedback || !std::isfinite(now_s)) {
      return;
    }
    if ((fb.error_flags & meister::proto::kFbErrorSensor) != 0) {
      return;
    }
    if (fb.encoders.empty()) {
      return;
    }
    const size_t n = fb.encoders.size();
    double mean_raw = 0.0;
    if (n >= 4 && n <= 8) {
      std::array<int16_t, 8> sorted{};
      for (size_t i = 0; i < n; ++i) {
        sorted[i] = fb.encoders[i];
      }
      std::sort(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(n));
      double sum = 0.0;
      for (size_t i = 1; i + 1 < n; ++i) {
        sum += static_cast<double>(sorted[i]);
      }
      mean_raw = sum / static_cast<double>(n - 2);
    } else {
      double sum = 0.0;
      for (int16_t v : fb.encoders) {
        sum += static_cast<double>(v);
      }
      mean_raw = sum / static_cast<double>(n);
    }
    if (!std::isfinite(cfg_.encoder_units_to_mps)) {
      return;
    }
    const double enc_vx = mean_raw * cfg_.encoder_units_to_mps;
    if (!std::isfinite(enc_vx)) {
      return;
    }
    enc_vx_ = enc_vx;
    has_enc_ = true;
    last_enc_time_s_ = now_s;

    // 6-wheel layout [FL, FR, ML, MR, RL, RR]: compute left/right kinematic wz and same-side
    // speed spread to detect wheel spin or lateral slip against IMU gyro.
    if (n == 6) {
      const double scale = std::fabs(cfg_.encoder_units_to_mps);
      const double fl = static_cast<double>(fb.encoders[0]);
      const double fr = static_cast<double>(fb.encoders[1]);
      const double ml = static_cast<double>(fb.encoders[2]);
      const double mr = static_cast<double>(fb.encoders[3]);
      const double rl = static_cast<double>(fb.encoders[4]);
      const double rr = static_cast<double>(fb.encoders[5]);
      const double v_left = ((fl + ml + rl) / 3.0) * cfg_.encoder_units_to_mps;
      const double v_right = ((fr + mr + rr) / 3.0) * cfg_.encoder_units_to_mps;
      const double spread_l = (std::max({fl, ml, rl}) - std::min({fl, ml, rl})) * scale;
      const double spread_r = (std::max({fr, mr, rr}) - std::min({fr, mr, rr})) * scale;
      enc_same_side_spread_ = std::max(spread_l, spread_r);
      enc_wz_ = (std::isfinite(cfg_.track_width_m) && cfg_.track_width_m > 1e-3)
                    ? ((v_right - v_left) / cfg_.track_width_m)
                    : 0.0;
      has_enc_diff_ = true;
    } else {
      has_enc_diff_ = false;
    }
  }

  /// Update linear/yaw velocity from 6-wheel linear speeds [FL, FR, ML, MR, RL, RR] in m/s
  /// (e.g. from /foc/wheel_states). Uses a trimmed mean plus per-wheel 4WS residual rejection.
  void UpdateWheelVelocitiesMps(const std::array<double, 6>& wheel_mps, double now_s) noexcept {
    if (!std::isfinite(now_s)) {
      return;
    }
    for (double v : wheel_mps) {
      if (!std::isfinite(v)) {
        return;
      }
    }
    std::array<double, 6> sorted = wheel_mps;
    std::sort(sorted.begin(), sorted.end());
    const double trimmed_mean = (sorted[1] + sorted[2] + sorted[3] + sorted[4]) * 0.25;
    if (!std::isfinite(trimmed_mean)) {
      return;
    }

    // Predict each wheel's signed speed from the robust forward speed estimate and commanded
    // yaw rate, then exclude up to slip_max_excluded_wheels residual outliers.
    double wz_ref = 0.0;
    const double cmd_age = now_s - last_cmd_time_s_;
    if (last_cmd_time_s_ >= 0.0 && cmd_age >= 0.0 && cmd_age <= cfg_.cmd_timeout_s) {
      wz_ref = cmd_wz_;
    }
    const int max_excluded = std::max(0, std::min(cfg_.slip_max_excluded_wheels, 3));
    std::array<bool, 6> outlier{};
    int excluded = 0;
    double inlier_sum = 0.0;
    int inlier_count = 0;
    for (std::size_t i = 0; i < 6; ++i) {
      const double v_long = trimmed_mean - wz_ref * cfg_.wheel_y_m[i];
      const double v_lat = wz_ref * cfg_.wheel_x_m[i];
      const double predicted = std::copysign(std::hypot(v_long, v_lat), v_long);
      if (std::fabs(wheel_mps[i] - predicted) > cfg_.slip_wheel_residual_mps) {
        outlier[i] = true;
        ++excluded;
      }
    }
    if (excluded > 0 && excluded <= max_excluded && (6 - excluded) >= 4) {
      for (std::size_t i = 0; i < 6; ++i) {
        if (!outlier[i]) {
          inlier_sum += wheel_mps[i];
          ++inlier_count;
        }
      }
      enc_vx_ = (inlier_count > 0) ? (inlier_sum / static_cast<double>(inlier_count))
                                   : trimmed_mean;
    } else {
      enc_vx_ = trimmed_mean;
      if (excluded > max_excluded) {
        excluded = max_excluded;  // Report capped count when too many wheels disagree.
      }
    }
    state_.wheel_outliers = excluded;
    has_enc_ = true;
    has_foc_wheel_ = true;
    last_enc_time_s_ = now_s;

    const double fl = wheel_mps[0];
    const double fr = wheel_mps[1];
    const double ml = wheel_mps[2];
    const double mr = wheel_mps[3];
    const double rl = wheel_mps[4];
    const double rr = wheel_mps[5];
    const double v_left = (fl + ml + rl) / 3.0;
    const double v_right = (fr + mr + rr) / 3.0;
    const double spread_l = std::max({fl, ml, rl}) - std::min({fl, ml, rl});
    const double spread_r = std::max({fr, mr, rr}) - std::min({fr, mr, rr});
    enc_same_side_spread_ = std::max(spread_l, spread_r);
    enc_wz_ = (std::isfinite(cfg_.track_width_m) && cfg_.track_width_m > 1e-3)
                  ? ((v_right - v_left) / cfg_.track_width_m)
                  : 0.0;
    has_enc_diff_ = true;
  }

  void UpdateImuReport(const ImuReport& imu, double now_s) noexcept {
    if (!std::isfinite(now_s)) {
      return;
    }
    if (cfg_.imu_require_gyro_calib) {
      const uint8_t gyro_calib = static_cast<uint8_t>((imu.calib >> 4) & 0x03U);
      if (gyro_calib < cfg_.imu_min_gyro_calib) {
        return;
      }
    }

    constexpr double kTenthsDegToRad = M_PI / 1800.0;
    const double raw_yaw = WrapAngle(static_cast<double>(imu.yaw_tenths) * kTenthsDegToRad);
    UpdateImuSample(raw_yaw, std::numeric_limits<double>::quiet_NaN(), now_s);
  }

  /// Update IMU state from high-precision sensor_msgs/Imu (0.01 deg yaw + direct gyro_z rad/s).
  /// Optional pitch/roll project forward travel onto the horizontal plane on slopes.
  void UpdateImuSample(double raw_yaw_rad, double gyro_z_rad_s, double now_s,
                       double pitch_rad = std::numeric_limits<double>::quiet_NaN(),
                       double roll_rad = std::numeric_limits<double>::quiet_NaN()) noexcept {
    if (!std::isfinite(now_s) || !std::isfinite(raw_yaw_rad)) {
      return;
    }
    if (std::isfinite(pitch_rad)) {
      pitch_rad_ = std::clamp(pitch_rad, -cfg_.max_slope_pitch_rad, cfg_.max_slope_pitch_rad);
      state_.pitch_rad = pitch_rad_;
    }
    (void)roll_rad;
    const double raw_yaw = WrapAngle(raw_yaw_rad);
    const bool has_direct_gyro = std::isfinite(gyro_z_rad_s);

    if (!has_imu_) {
      imu_yaw_offset_ = WrapAngle(raw_yaw - state_.yaw);
      has_imu_ = true;
      last_imu_yaw_ = state_.yaw;
      last_raw_yaw_ = raw_yaw;
      last_imu_time_s_ = now_s;
      if (has_direct_gyro) {
        imu_wz_ = gyro_z_rad_s;
        has_direct_gyro_ = true;
      }
      return;
    }

    const double dt = now_s - last_imu_time_s_;
    if (has_direct_gyro) {
      if (std::fabs(gyro_z_rad_s) > 12.0) {
        return;
      }
      if (dt > 1e-4 && dt < 0.5) {
        const double alpha = std::clamp(dt / (dt + 0.008), 0.25, 0.92);
        imu_wz_ = has_direct_gyro_ ? ((1.0 - alpha) * imu_wz_ + alpha * gyro_z_rad_s)
                                   : gyro_z_rad_s;
      } else {
        imu_wz_ = gyro_z_rad_s;
      }
      has_direct_gyro_ = true;
    } else if (dt > 1e-3 && dt < 0.5) {
      const double dyaw = WrapAngle(raw_yaw - last_raw_yaw_);
      const double raw_wz = dyaw / dt;
      if (std::fabs(raw_wz) > cfg_.imu_max_jump_rad_per_s) {
        ++state_.imu_rejected_jumps;
        imu_yaw_offset_ = WrapAngle(raw_yaw - state_.yaw);
        last_raw_yaw_ = raw_yaw;
        last_imu_yaw_ = state_.yaw;
        last_imu_time_s_ = now_s;
        return;
      }
      const double alpha = std::clamp(dt / (dt + 0.02), 0.15, 0.85);
      imu_wz_ = (1.0 - alpha) * imu_wz_ + alpha * raw_wz;
    } else if (dt >= 0.5 || dt < 0.0) {
      // Clear stale angular-rate estimate after an IMU dropout or clock jump.
      imu_wz_ = 0.0;
    }

    last_raw_yaw_ = raw_yaw;
    last_imu_yaw_ = WrapAngle(raw_yaw - imu_yaw_offset_);
    last_imu_time_s_ = now_s;
  }

  const OdometryState& Step(double now_s) noexcept {
    if (!std::isfinite(now_s)) {
      return state_;
    }
    if (last_step_time_s_ < 0.0) {
      last_step_time_s_ = now_s;
      return state_;
    }

    const double dt = now_s - last_step_time_s_;
    last_step_time_s_ = now_s;
    if (dt <= 0.0 || dt > 1.0) {
      has_prev_vel_ = false;
      return state_;
    }

    const double enc_age = now_s - last_enc_time_s_;
    const bool enc_fresh = (cfg_.use_encoder_feedback || has_foc_wheel_) && has_enc_ &&
                           last_enc_time_s_ >= 0.0 &&
                           enc_age >= 0.0 && enc_age <= cfg_.encoder_timeout_s;
    const double cmd_age = now_s - last_cmd_time_s_;
    const bool cmd_fresh =
        last_cmd_time_s_ >= 0.0 && cmd_age >= 0.0 && cmd_age <= cfg_.cmd_timeout_s;

    double vx = 0.0;
    double wz = 0.0;
    state_.using_encoder_feedback = enc_fresh;

    if (enc_fresh) {
      vx = enc_vx_;
      if (cmd_fresh) {
        if (std::fabs(vx) >= 0.01) {
          const double max_wz = std::fabs(vx) * max_kappa_;
          wz = std::clamp(cmd_wz_, -max_wz, +max_wz);
        } else if (cfg_.four_wheel_steering) {
          wz = (max_pivot_wz_ > 0.0) ? std::clamp(cmd_wz_, -max_pivot_wz_, +max_pivot_wz_) : cmd_wz_;
        }
      }
    } else if (cmd_fresh) {
      vx = cmd_vx_;
      wz = cmd_wz_;
    }

    const double imu_age = now_s - last_imu_time_s_;
    const bool imu_fresh =
        has_imu_ && last_imu_time_s_ >= 0.0 && imu_age >= 0.0 && imu_age < 0.5;

    // Learn stationary gyro bias online when robot is commanded/measured at rest.
    const bool stationary = std::fabs(vx) < 1e-3 && std::fabs(wz) < 1e-3;
    if (imu_fresh && stationary && std::fabs(imu_wz_) < 0.05) {
      imu_wz_bias_ = 0.98 * imu_wz_bias_ + 0.02 * imu_wz_;
    }
    const double imu_wz_corr = imu_wz_ - imu_wz_bias_;

    // Trapezoidal (RK2) velocity interpolation between previous and current step eliminates
    // O(dt) phase lag during continuous acceleration and clothoid cornering.
    const bool use_trap = has_prev_vel_ && dt <= 0.15;
    const double vx_int = use_trap ? (0.5 * (prev_vx_ + vx)) : vx;
    double wz_int = use_trap ? (0.5 * (prev_wz_ + wz)) : wz;

    const double pred_yaw = WrapAngle(state_.yaw + wz_int * dt);
    double next_yaw = pred_yaw;

    if (imu_fresh) {
      if (cfg_.imu_use_differential_yaw) {
        // ZUPT deadband: suppress residual MEMS gyro white noise while parked without
        // blocking real external rotation (>= 0.015 rad/s ~ 0.86 deg/s).
        if (stationary && std::fabs(imu_wz_corr) < 0.015) {
          wz = 0.0;
          next_yaw = state_.yaw;
        } else if (std::isfinite(cfg_.imu_max_innovation_rad_per_s) &&
            std::fabs(imu_wz_corr - wz) <= cfg_.imu_max_innovation_rad_per_s) {
          const double raw_alpha =
              std::isfinite(cfg_.imu_wz_fusion_gain) ? cfg_.imu_wz_fusion_gain : 0.0;
          const double alpha = std::clamp(raw_alpha, 0.0, 1.0);
          wz = (1.0 - alpha) * wz + alpha * imu_wz_corr;
          wz_int = use_trap ? (0.5 * (prev_wz_ + wz)) : wz;
          next_yaw = WrapAngle(state_.yaw + wz_int * dt);
        }
      } else {
        const double raw_gain =
            std::isfinite(cfg_.imu_yaw_fusion_gain) ? cfg_.imu_yaw_fusion_gain : 0.0;
        const double gain = std::clamp(raw_gain, 0.0, 1.0);
        const double innovation = WrapAngle(last_imu_yaw_ - pred_yaw);
        next_yaw = WrapAngle(pred_yaw + gain * innovation);
        wz = 0.3 * wz + 0.7 * imu_wz_corr;
      }
    }

    // Exact circular-arc integration via sinc(dyaw/2) with Taylor series for small angles.
    const double dyaw = WrapAngle(next_yaw - state_.yaw);
    const double half = 0.5 * dyaw;
    const double half_sq = half * half;
    const double sinc_half =
        std::fabs(half) < 1e-4
            ? (1.0 - half_sq / 6.0 + (half_sq * half_sq) / 120.0)
            : (std::sin(half) / half);
    const double mid_yaw = state_.yaw + half;
    // Project body-forward travel onto the horizontal plane when IMU reports a slope pitch.
    const double slope_scale = std::cos(pitch_rad_);
    const double chord = vx_int * slope_scale * dt * sinc_half;

    // Detect wheel slip from same-side wheel speed divergence or encoder-vs-IMU yaw-rate mismatch
    // and inflate translational covariance so downstream AMCL/SLAM trusts LiDAR scans during slip.
    if (enc_fresh && has_enc_diff_) {
      // During 4WS counter-phase turns, corner wheels travel on a larger radius than middle wheels
      // (hypot(L/2, W/2) vs W/2), creating a structural same-side speed spread that is not slip.
      double expected_spread = 0.0;
      if (cfg_.four_wheel_steering && std::isfinite(cfg_.wheelbase_m) &&
          std::isfinite(cfg_.track_width_m)) {
        const double half_l = 0.5 * std::max(cfg_.wheelbase_m, 0.0);
        const double half_w = 0.5 * std::max(cfg_.track_width_m, 0.0);
        const double corner_r = std::hypot(half_l, half_w);
        expected_spread = std::fabs(wz) * std::max(0.0, corner_r - half_w);
      }
      const double excess_spread = std::max(0.0, enc_same_side_spread_ - expected_spread);
      const double spread_ratio =
          (std::isfinite(cfg_.slip_wheel_spread_mps) && cfg_.slip_wheel_spread_mps > 1e-6)
              ? (excess_spread / cfg_.slip_wheel_spread_mps)
              : 0.0;
      const bool in_place_4ws_turn =
          cfg_.four_wheel_steering && std::fabs(vx) < 0.05 && std::fabs(wz) > 0.15;
      const double wz_ratio =
          (!in_place_4ws_turn && imu_fresh && std::isfinite(cfg_.slip_wz_mismatch_rad_s) &&
           cfg_.slip_wz_mismatch_rad_s > 1e-6)
              ? (std::fabs(enc_wz_ - imu_wz_corr) / cfg_.slip_wz_mismatch_rad_s)
              : 0.0;
      const double slip_metric = std::max(spread_ratio, wz_ratio);
      const double max_scale =
          (std::isfinite(cfg_.slip_max_cov_scale) && cfg_.slip_max_cov_scale >= 1.0)
              ? cfg_.slip_max_cov_scale
              : 10.0;
      if (slip_metric > 1.0) {
        state_.slip_detected = true;
        const double target_scale = std::clamp(slip_metric * slip_metric, 1.0, max_scale);
        state_.slip_cov_scale = std::max(state_.slip_cov_scale, target_scale);
      } else {
        state_.slip_detected = false;
        state_.slip_cov_scale = 1.0 + (state_.slip_cov_scale - 1.0) * std::exp(-3.0 * dt);
      }
    } else {
      state_.slip_detected = false;
      state_.slip_cov_scale = 1.0;
    }

    state_.x += chord * std::cos(mid_yaw);
    state_.y += chord * std::sin(mid_yaw);
    state_.yaw = next_yaw;
    state_.vx = vx;
    state_.wz = wz;
    state_.using_imu_yaw = imu_fresh;
    state_.qz = std::sin(0.5 * state_.yaw);
    state_.qw = std::cos(0.5 * state_.yaw);
    prev_vx_ = vx;
    prev_wz_ = wz;
    has_prev_vel_ = true;
    return state_;
  }

  const OdometryState& state() const noexcept { return state_; }
  const OdometryConfig& config() const noexcept { return cfg_; }

  static double WrapAngle(double rad) noexcept {
    return std::remainder(rad, 2.0 * M_PI);
  }

 private:
  static double ComputeMaxKappa(const OdometryConfig& cfg) noexcept {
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

  static double ComputeMaxPivotWz(const OdometryConfig& cfg) noexcept {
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

  OdometryConfig cfg_;
  double max_kappa_ = 0.0;
  double max_pivot_wz_ = 0.0;
  OdometryState state_{};
  bool has_imu_ = false;
  double imu_yaw_offset_ = 0.0;
  double last_raw_yaw_ = 0.0;
  double last_imu_yaw_ = 0.0;
  double last_imu_time_s_ = -1.0;
  double imu_wz_ = 0.0;
  double imu_wz_bias_ = 0.0;
  bool has_direct_gyro_ = false;
  double pitch_rad_ = 0.0;
  bool has_enc_ = false;
  bool has_foc_wheel_ = false;
  double enc_vx_ = 0.0;
  bool has_enc_diff_ = false;
  double enc_wz_ = 0.0;
  double enc_same_side_spread_ = 0.0;
  double last_enc_time_s_ = -1.0;
  double cmd_vx_ = 0.0;
  double cmd_wz_ = 0.0;
  double last_cmd_time_s_ = -1.0;
  double last_step_time_s_ = -1.0;
  bool has_prev_vel_ = false;
  double prev_vx_ = 0.0;
  double prev_wz_ = 0.0;
};

}  // namespace umeonigiri_serial_bridge
