// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "umeonigiri_serial_bridge/odometry_types.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

inline bool ExternalImuOwnsFusion(bool enabled, bool has_sample, double now_s,
                                  double sample_time_s) noexcept {
  const double age = now_s - sample_time_s;
  return enabled && has_sample && age >= 0.0 && age <= 0.25;
}

/// Feed the main-board IMU into odometry only while the external IMU is not fresh.
/// Generic over AckermannImuOdometry and OdometryPublisher so the node and tests share one path.
template <typename OdometryT>
inline void RouteOnboardImuReport(bool external_owns_fusion, const ImuReport& imu,
                                  double now_s, OdometryT& odometry) {
  if (!external_owns_fusion) {
    odometry.UpdateImuReport(imu, now_s);
  }
}

/// IMU yaw / gyro state shared by AckermannImuOdometry (extracted for R1 file size).
struct ImuFusionState {
  bool has_imu{false};
  double imu_yaw_offset{0.0};
  double last_raw_yaw{0.0};
  double last_imu_yaw{0.0};
  double last_imu_time_s{-1.0};
  double imu_wz{0.0};
  double imu_wz_bias{0.0};
  double imu_wz_bias_var{1e-3};
  bool has_direct_gyro{false};
  double pitch_rad{0.0};

  /// Online 1D Kalman gyro-bias update (ZUPT at rest + observability-gated moving update).
  void UpdateGyroBias(double dt, bool stationary, bool moving_trusted, double kin_wz) noexcept {
    if (!std::isfinite(dt) || dt <= 0.0) return;
    constexpr double kBiasProcessQ = 5e-5;  // [(rad/s)^2 / s] thermal/vibration bias random walk
    imu_wz_bias_var = std::min(1e-2, imu_wz_bias_var + kBiasProcessQ * dt);
    if (stationary && std::fabs(imu_wz) < 0.08) {
      constexpr double kRZupt = 4e-4;
      const double k = imu_wz_bias_var / (imu_wz_bias_var + kRZupt);
      imu_wz_bias = std::clamp(imu_wz_bias + k * (imu_wz - imu_wz_bias), -0.15, 0.15);
      imu_wz_bias_var = (1.0 - k) * imu_wz_bias_var;
    } else if (moving_trusted && std::isfinite(kin_wz)) {
      const double z_bias = imu_wz - kin_wz;
      if (std::fabs(z_bias - imu_wz_bias) < 0.15) {
        constexpr double kRMove = 0.01;
        const double k = imu_wz_bias_var / (imu_wz_bias_var + kRMove);
        imu_wz_bias = std::clamp(imu_wz_bias + k * (z_bias - imu_wz_bias), -0.15, 0.15);
        imu_wz_bias_var = (1.0 - k) * imu_wz_bias_var;
      }
    }
  }

  /// Slip-covariance-adaptive yaw-rate fusion weight: matches nominal alpha when
  /// slip_cov_scale == 1 and smoothly shifts trust to IMU as wheel slip inflates R_kin.
  static double AdaptiveImuWzGain(double nominal_alpha, double slip_cov_scale) noexcept {
    const double a = std::clamp(std::isfinite(nominal_alpha) ? nominal_alpha : 0.0, 0.0, 1.0);
    if (a <= 0.0 || a >= 1.0) return a;
    const double s = (std::isfinite(slip_cov_scale) && slip_cov_scale > 1.0) ? slip_cov_scale : 1.0;
    return (a * s) / (a * s + (1.0 - a));
  }

  void UpdateImuReport(const ImuReport& imu, double now_s, const OdometryConfig& cfg,
                       OdometryState& state) noexcept {
    if (!std::isfinite(now_s)) return;
    if (cfg.imu_require_gyro_calib) {
      const uint8_t gyro_calib = static_cast<uint8_t>((imu.calib >> 4) & 0x03U);
      if (gyro_calib < cfg.imu_min_gyro_calib) return;
    }
    constexpr double kTenthsDegToRad = M_PI / 1800.0;
    const double raw_yaw = WrapAngle(static_cast<double>(imu.yaw_tenths) * kTenthsDegToRad);
    const double pitch = static_cast<double>(imu.pitch_tenths) * kTenthsDegToRad;
    const double roll = static_cast<double>(imu.roll_tenths) * kTenthsDegToRad;
    UpdateSample(raw_yaw, std::numeric_limits<double>::quiet_NaN(), now_s, pitch, roll, cfg, state);
  }

  void UpdateSample(double raw_yaw_rad, double gyro_z_rad_s, double now_s, double pitch_rad,
                    double roll_rad, const OdometryConfig& cfg, OdometryState& state) noexcept {
    (void)roll_rad;
    if (!std::isfinite(now_s) || !std::isfinite(raw_yaw_rad)) return;
    if (std::isfinite(pitch_rad)) {
      this->pitch_rad = std::clamp(pitch_rad, -cfg.max_slope_pitch_rad, cfg.max_slope_pitch_rad);
      state.pitch_rad = this->pitch_rad;
    }
    const double raw_yaw = WrapAngle(raw_yaw_rad);
    const bool has_direct_gyro_in = std::isfinite(gyro_z_rad_s);
    if (!has_imu) {
      imu_yaw_offset = WrapAngle(raw_yaw - state.yaw);
      has_imu = true;
      last_imu_yaw = state.yaw;
      last_raw_yaw = raw_yaw;
      last_imu_time_s = now_s;
      if (has_direct_gyro_in) {
        imu_wz = gyro_z_rad_s;
        has_direct_gyro = true;
      }
      return;
    }
    const double dt = now_s - last_imu_time_s;
    if (has_direct_gyro_in) {
      if (std::fabs(gyro_z_rad_s) > 12.0) return;
      if (dt > 1e-4 && dt < 0.5) {
        const double alpha = std::clamp(dt / (dt + 0.008), 0.25, 0.92);
        imu_wz = has_direct_gyro ? ((1.0 - alpha) * imu_wz + alpha * gyro_z_rad_s)
                                 : gyro_z_rad_s;
      } else {
        imu_wz = gyro_z_rad_s;
      }
      has_direct_gyro = true;
    } else if (dt > 1e-3 && dt < 0.5) {
      const double dyaw = WrapAngle(raw_yaw - last_raw_yaw);
      const double raw_wz = dyaw / dt;
      if (std::fabs(raw_wz) > cfg.imu_max_jump_rad_per_s) {
        ++state.imu_rejected_jumps;
        imu_yaw_offset = WrapAngle(raw_yaw - state.yaw);
        last_raw_yaw = raw_yaw;
        last_imu_yaw = state.yaw;
        last_imu_time_s = now_s;
        return;
      }
      const double alpha = std::clamp(dt / (dt + 0.02), 0.15, 0.85);
      imu_wz = (1.0 - alpha) * imu_wz + alpha * raw_wz;
    } else if (dt >= 0.5 || dt < 0.0) {
      imu_wz = 0.0;
    }
    last_raw_yaw = raw_yaw;
    last_imu_yaw = WrapAngle(raw_yaw - imu_yaw_offset);
    last_imu_time_s = now_s;
  }

};

}  // namespace umeonigiri_serial_bridge
