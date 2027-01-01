// SPDX-License-Identifier: MIT
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include "umeonigiri_serial_bridge/odometry_imu_fusion.hpp"
#include "umeonigiri_serial_bridge/odometry_slip_detector.hpp"
#include "umeonigiri_serial_bridge/odometry_steer_wls.hpp"
#include "umeonigiri_serial_bridge/odometry_types.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"
namespace umeonigiri_serial_bridge {
class AckermannImuOdometry {
 public:
  explicit AckermannImuOdometry(const OdometryConfig& cfg = OdometryConfig{})
      : cfg_(cfg),
        max_kappa_(ComputeMaxKappa(cfg)),
        max_pivot_wz_(ComputeMaxPivotWz(cfg)) {}
  void UpdateTwistCommand(double vx, double wz, double now_s) noexcept {
    if (!std::isfinite(vx) || !std::isfinite(wz) || !std::isfinite(now_s)) return;
    cmd_vx_ = (cfg_.max_linear_vel_mps > 0.0 && std::isfinite(cfg_.max_linear_vel_mps))
                  ? std::clamp(vx, -cfg_.max_linear_vel_mps, +cfg_.max_linear_vel_mps)
                  : vx;
    if (std::fabs(cmd_vx_) >= 0.01) {
      const double max_wz = std::fabs(cmd_vx_) * max_kappa_;
      cmd_wz_ = std::clamp(wz, -max_wz, +max_wz);
    } else if (cfg_.four_wheel_steering) {
      cmd_wz_ = (max_pivot_wz_ > 0.0) ? std::clamp(wz, -max_pivot_wz_, +max_pivot_wz_) : wz;
    } else {
      cmd_wz_ = 0.0;
    }
    last_cmd_time_s_ = now_s;
  }
  void UpdateWheelFeedback(const Feedback& fb, double now_s) noexcept {
    if (!cfg_.use_encoder_feedback || !fb.has_encoders || !std::isfinite(now_s)) return;
    if ((fb.error_flags & meister::proto::kFbErrorSensor) != 0) return;
    if (fb.encoders.empty() || !std::isfinite(cfg_.encoder_units_to_mps)) return;
    double enc_vx = 0.0, enc_wz = 0.0, spread = 0.0;
    bool has_diff = false;
    AnalyzeEncoderFeedback(fb, cfg_, enc_vx, enc_wz, spread, has_diff, wheel_speed_mps_);
    if (!std::isfinite(enc_vx)) return;
    enc_vx_ = enc_vx;
    enc_wz_ = enc_wz;
    enc_same_side_spread_ = spread;
    has_enc_diff_ = has_diff;
    has_enc_ = true;
    last_enc_time_s_ = now_s;
    if (has_diff) {
      has_wheel_speeds_ = true;
      last_wheel_speed_time_s_ = now_s;
    }
  }
  void UpdateWheelVelocitiesMps(const std::array<double, 6>& wheel_mps, double now_s) noexcept {
    if (!std::isfinite(now_s)) return;
    for (double v : wheel_mps) {
      if (!std::isfinite(v)) return;
    }
    double wz_ref = 0.0;
    const double cmd_age = now_s - last_cmd_time_s_;
    if (last_cmd_time_s_ >= 0.0 && cmd_age >= 0.0 && cmd_age <= cfg_.cmd_timeout_s) {
      wz_ref = cmd_wz_;
    }
    double enc_vx = 0.0, enc_wz = 0.0, spread = 0.0;
    int outliers = 0;
    bool has_diff = false;
    EstimateWheelVelocitiesMps(wheel_mps, wz_ref, cfg_, enc_vx, enc_wz, spread, outliers,
                               has_diff);
    if (!std::isfinite(enc_vx)) return;
    enc_vx_ = enc_vx;
    enc_wz_ = enc_wz;
    enc_same_side_spread_ = spread;
    has_enc_diff_ = has_diff;
    state_.wheel_outliers = outliers;
    has_enc_ = true;
    has_foc_wheel_ = true;
    last_enc_time_s_ = now_s;
    last_foc_time_s_ = now_s;
    wheel_speed_mps_ = wheel_mps;
    last_wheel_speed_time_s_ = now_s;
    has_wheel_speeds_ = true;
  }
  void UpdateSteerAnglesRad(const std::array<double, 4>& delta_rad, double now_s) noexcept {
    if (!std::isfinite(now_s)) return;
    for (double d : delta_rad) {
      if (!std::isfinite(d) || std::fabs(d) > 1.2) return;
    }
    steer_rad_ = delta_rad;
    has_steer_angles_ = true;
    last_steer_time_s_ = now_s;
  }
  void UpdateImuReport(const ImuReport& imu, double now_s) noexcept {
    imu_.UpdateImuReport(imu, now_s, cfg_, state_);
  }
  void UpdateImuSample(double raw_yaw_rad, double gyro_z_rad_s, double now_s,
                       double pitch_rad = std::numeric_limits<double>::quiet_NaN(),
                       double roll_rad = std::numeric_limits<double>::quiet_NaN()) noexcept {
    imu_.UpdateSample(raw_yaw_rad, gyro_z_rad_s, now_s, pitch_rad, roll_rad, cfg_, state_);
  }
  const OdometryState& Step(double now_s) noexcept {
    if (!std::isfinite(now_s)) return state_;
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
                           last_enc_time_s_ >= 0.0 && enc_age >= 0.0 &&
                           enc_age <= cfg_.encoder_timeout_s;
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
          wz = (max_pivot_wz_ > 0.0) ? std::clamp(cmd_wz_, -max_pivot_wz_, +max_pivot_wz_)
                                     : cmd_wz_;
        }
      }
    } else if (cmd_fresh) {
      vx = cmd_vx_;
      wz = cmd_wz_;
    }
    double vy = 0.0;
    state_.using_steer_feedback = false;
    SteerWlsResult wls{};
    const double steer_age = now_s - last_steer_time_s_;
    const bool steer_fresh = has_steer_angles_ && last_steer_time_s_ >= 0.0 &&
                             steer_age >= 0.0 && steer_age <= cfg_.steer_timeout_s;
    if (steer_fresh) {
      steer_est_ = steer_rad_;
      has_steer_estimate_ = true;
    } else if (dt > 0.0 && dt <= 0.5 && cfg_.four_wheel_steering &&
               (has_steer_estimate_ || cmd_fresh)) {
      const double max_steer = std::max(0.05, cfg_.max_steering_deg) * M_PI / 180.0;
      const double tau = std::max(0.01, cfg_.steer_time_constant_s);
      const double max_step = std::max(0.05, cfg_.max_steer_rate_rad_s) * dt;
      const double alpha = std::clamp(dt / tau, 0.0, 1.0);
      static constexpr int kWheel[4] = {0, 1, 4, 5};
      for (int k = 0; k < 4; ++k) {
        const double wx = cfg_.wheel_x_m[static_cast<std::size_t>(kWheel[k])];
        const double wy = cfg_.wheel_y_m[static_cast<std::size_t>(kWheel[k])];
        const double vx_ref = cmd_fresh ? cmd_vx_ : prev_vx_;
        const double wz_ref = cmd_fresh ? cmd_wz_ : prev_wz_;
        const double denom = vx_ref - wz_ref * wy;
        const double target = SteeringFallbackTarget(vx_ref, wz_ref, wx, wy, denom,
                                                     max_steer);
        const double delta = std::clamp(alpha * (target - steer_est_[k]), -max_step, max_step);
        steer_est_[static_cast<std::size_t>(k)] =
            std::clamp(steer_est_[static_cast<std::size_t>(k)] + delta, -max_steer, max_steer);
      }
      has_steer_estimate_ = true;
    }
    const double wheel_age = now_s - last_wheel_speed_time_s_;
    const bool wheel_fresh = has_wheel_speeds_ && last_wheel_speed_time_s_ >= 0.0 &&
                             wheel_age >= 0.0 && wheel_age <= cfg_.wheel_speed_timeout_s;
    if (cfg_.four_wheel_steering && cfg_.use_steer_angle_wls && enc_fresh && wheel_fresh &&
        (steer_fresh || has_steer_estimate_)) {
      const auto& steer = steer_fresh ? steer_rad_ : steer_est_;
      wls = SolveSixWheelSteerWls(wheel_speed_mps_, steer, cfg_.wheel_x_m, cfg_.wheel_y_m,
                                  cfg_.slip_wheel_residual_mps, cfg_.slip_max_excluded_wheels);
      if (wls.valid) {
        const double vmax =
            (std::isfinite(cfg_.max_linear_vel_mps) && cfg_.max_linear_vel_mps > 0.0)
                ? cfg_.max_linear_vel_mps
                : 10.0;
        vx = std::clamp(wls.vx, -vmax, vmax);
        vy = std::isfinite(wls.vy) ? wls.vy : 0.0;
        wz = std::isfinite(wls.wz) ? wls.wz : wz;
        state_.using_steer_feedback = true;
        state_.wheel_outliers = wls.excluded;
      }
    }
    const double imu_age = now_s - imu_.last_imu_time_s;
    const bool imu_fresh =
        imu_.has_imu && imu_.last_imu_time_s >= 0.0 && imu_age >= 0.0 && imu_age < 0.5;
    const bool stationary = std::fabs(vx) < 1e-3 && std::fabs(wz) < 1e-3;
    const bool moving_trusted =
        !stationary && enc_fresh && state_.using_steer_feedback &&
        !state_.slip_detected && state_.wheel_outliers == 0;
    if (imu_fresh) {
      imu_.UpdateGyroBias(dt, stationary, moving_trusted, wz);
    }
    state_.gyro_bias_rad_s = imu_.imu_wz_bias;
    const double imu_wz_corr = imu_.imu_wz - imu_.imu_wz_bias;
    const bool use_trap = has_prev_vel_ && dt <= 0.15;
    const double vx_int = use_trap ? (0.5 * (prev_vx_ + vx)) : vx;
    double wz_int = use_trap ? (0.5 * (prev_wz_ + wz)) : wz;
    const double pred_yaw = WrapAngle(state_.yaw + wz_int * dt);
    double next_yaw = pred_yaw;
    if (imu_fresh) {
      if (cfg_.imu_use_differential_yaw) {
        if (stationary && std::fabs(imu_wz_corr) < 0.015) {
          wz = 0.0;
          next_yaw = state_.yaw;
        } else if (std::isfinite(cfg_.imu_max_innovation_rad_per_s) &&
                   std::fabs(imu_wz_corr - wz) <= cfg_.imu_max_innovation_rad_per_s) {
          const double raw_alpha =
              std::isfinite(cfg_.imu_wz_fusion_gain) ? cfg_.imu_wz_fusion_gain : 0.0;
          const double alpha =
              ImuFusionState::AdaptiveImuWzGain(raw_alpha, slip_detector_.cov_scale());
          wz = (1.0 - alpha) * wz + alpha * imu_wz_corr;
          wz_int = use_trap ? (0.5 * (prev_wz_ + wz)) : wz;
          next_yaw = WrapAngle(state_.yaw + wz_int * dt);
        }
      } else {
        const double raw_gain =
            std::isfinite(cfg_.imu_yaw_fusion_gain) ? cfg_.imu_yaw_fusion_gain : 0.0;
        const double gain = std::clamp(raw_gain, 0.0, 1.0);
        const double innovation = WrapAngle(imu_.last_imu_yaw - pred_yaw);
        next_yaw = WrapAngle(pred_yaw + gain * innovation);
        wz = 0.3 * wz + 0.7 * imu_wz_corr;
      }
    }
    const double dyaw = WrapAngle(next_yaw - state_.yaw);
    const double half = 0.5 * dyaw;
    const double half_sq = half * half;
    const double sinc_half = std::fabs(half) < 1e-4 ? (1.0 - half_sq / 6.0 + (half_sq * half_sq) / 120.0) : (std::sin(half) / half);
    const double mid_yaw = state_.yaw + half; const double slope_scale = std::cos(imu_.pitch_rad);
    const double chord = vx_int * slope_scale * dt * sinc_half;
    const double lat_chord = vy * slope_scale * dt * sinc_half;
    state_.slip_detected = slip_detector_.Update(enc_fresh, has_enc_diff_, enc_same_side_spread_, enc_wz_, imu_fresh, imu_wz_corr, vx, wz, dt, cfg_);
    state_.slip_cov_scale = slip_detector_.cov_scale();
    state_.x += chord * std::cos(mid_yaw) - lat_chord * std::sin(mid_yaw);
    state_.y += chord * std::sin(mid_yaw) + lat_chord * std::cos(mid_yaw);
    state_.yaw = next_yaw;
    state_.vx = vx;
    state_.vy = vy;
    state_.wz = wz;
    uint8_t degraded = 0;
    constexpr double kTimeoutS = 0.30;
    if (last_foc_time_s_ < 0.0 || now_s - last_foc_time_s_ > kTimeoutS) {
      degraded |= kDegradedFocTimeout;
    }
    if (!imu_.has_imu || imu_.last_imu_time_s < 0.0 ||
        now_s - imu_.last_imu_time_s > kTimeoutS) {
      degraded |= kDegradedImuTimeout;
    }
    if (!has_steer_angles_ || last_steer_time_s_ < 0.0 ||
        now_s - last_steer_time_s_ > cfg_.steer_timeout_s) {
      degraded |= kDegradedSteerFeedbackMissing;
    }
    if ((state_.slip_detected && state_.wheel_outliers > 0) || wls.multi_slip) {
      degraded |= kDegradedMultiWheelSlip;
    }
    state_.degraded_flags = degraded;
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
    return umeonigiri_serial_bridge::WrapAngle(rad);
  }
  // Steering angles live in [-pi/2, +pi/2]; reverse/odd atan2 solutions are reflected by pi.
  static double WrapSteerToHalfPi(double rad) noexcept {
    constexpr double kHalfPi = 1.5707963267948966;
    constexpr double kPi = 3.1415926535897932;
    double a = WrapAngle(rad);
    if (a > kHalfPi) {
      a -= kPi;
    } else if (a < -kHalfPi) {
      a += kPi;
    }
    return a;
  }
  static double SteeringFallbackTarget(double vx_ref, double wz_ref, double wx, double wy,
                                       double denom, double max_steer) noexcept {
    if (std::fabs(vx_ref) < 1e-4 && std::fabs(wz_ref) < 1e-4) return 0.0;
    if (std::fabs(vx_ref) < 1e-3 && std::fabs(wz_ref) >= 1e-6) {
      return std::clamp(-std::atan(wx / wy), -max_steer, max_steer);
    }
    if (std::fabs(denom) < 1e-3) {
      return std::copysign(max_steer, wz_ref * wx);
    }
    return std::clamp(WrapSteerToHalfPi(std::atan2(wz_ref * wx, denom)),
                      -max_steer, max_steer);
  }
 private:
  OdometryConfig cfg_;
  double max_kappa_ = 0.0;
  double max_pivot_wz_ = 0.0;
  OdometryState state_{};
  ImuFusionState imu_{};
  OdometrySlipDetector slip_detector_{};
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
  bool has_steer_angles_ = false;
  std::array<double, 4> steer_rad_{};
  std::array<double, 4> steer_est_{};
  bool has_steer_estimate_ = false;
  double last_steer_time_s_ = -1.0;
  std::array<double, 6> wheel_speed_mps_{};
  bool has_wheel_speeds_ = false;
  double last_wheel_speed_time_s_ = -1.0;
  double last_foc_time_s_ = -1.0;
};
}  // namespace umeonigiri_serial_bridge
