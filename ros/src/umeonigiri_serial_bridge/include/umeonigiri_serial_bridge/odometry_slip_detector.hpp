// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "umeonigiri_serial_bridge/odometry_types.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

/// Summarize 6-wheel FB_STATE encoder feedback (trimmed mean + same-side spread).
inline void AnalyzeEncoderFeedback(const Feedback& fb, const OdometryConfig& cfg,
                                   double& enc_vx, double& enc_wz, double& spread,
                                   bool& has_diff,
                                   std::array<double, 6>& wheel_speeds) noexcept {
  const std::size_t n = fb.encoders.size();
  double mean_raw = 0.0;
  if (n >= 4 && n <= 8) {
    std::array<int16_t, 8> sorted{};
    for (std::size_t i = 0; i < n; ++i) sorted[i] = fb.encoders[i];
    std::sort(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(n));
    double sum = 0.0;
    for (std::size_t i = 1; i + 1 < n; ++i) sum += static_cast<double>(sorted[i]);
    mean_raw = sum / static_cast<double>(n - 2);
  } else {
    double sum = 0.0;
    for (int16_t v : fb.encoders) sum += static_cast<double>(v);
    mean_raw = sum / static_cast<double>(n);
  }
  enc_vx = mean_raw * cfg.encoder_units_to_mps;
  enc_wz = 0.0;
  spread = 0.0;
  has_diff = false;
  if (n != 6) return;
  const double scale = std::fabs(cfg.encoder_units_to_mps);
  const double fl = fb.encoders[0], fr = fb.encoders[1];
  const double ml = fb.encoders[2], mr = fb.encoders[3];
  const double rl = fb.encoders[4], rr = fb.encoders[5];
  const double v_left = ((fl + ml + rl) / 3.0) * cfg.encoder_units_to_mps;
  const double v_right = ((fr + mr + rr) / 3.0) * cfg.encoder_units_to_mps;
  spread = std::max((std::max({fl, ml, rl}) - std::min({fl, ml, rl})) * scale,
                    (std::max({fr, mr, rr}) - std::min({fr, mr, rr})) * scale);
  enc_wz = (std::isfinite(cfg.track_width_m) && cfg.track_width_m > 1e-3)
               ? ((v_right - v_left) / cfg.track_width_m)
               : 0.0;
  has_diff = true;
  for (std::size_t i = 0; i < 6; ++i) {
    wheel_speeds[i] = static_cast<double>(fb.encoders[i]) * cfg.encoder_units_to_mps;
  }
}

/// Summarize FOC wheel speeds [FL, FR, ML, MR, RL, RR] with per-wheel residual outlier
/// rejection against the commanded yaw rate.
inline void EstimateWheelVelocitiesMps(const std::array<double, 6>& wheel_mps, double wz_ref,
                                       const OdometryConfig& cfg, double& enc_vx,
                                       double& enc_wz, double& spread, int& wheel_outliers,
                                       bool& has_diff) noexcept {
  std::array<double, 6> sorted = wheel_mps;
  std::sort(sorted.begin(), sorted.end());
  const double trimmed_mean = (sorted[1] + sorted[2] + sorted[3] + sorted[4]) * 0.25;
  const int max_excluded = std::max(0, std::min(cfg.slip_max_excluded_wheels, 3));
  std::array<bool, 6> outlier{};
  int excluded = 0;
  double inlier_sum = 0.0;
  int inlier_count = 0;
  for (std::size_t i = 0; i < 6; ++i) {
    const double v_long = trimmed_mean - wz_ref * cfg.wheel_y_m[i];
    const double v_lat = wz_ref * cfg.wheel_x_m[i];
    const double predicted = std::copysign(std::hypot(v_long, v_lat), v_long);
    if (std::fabs(wheel_mps[i] - predicted) > cfg.slip_wheel_residual_mps) {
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
    enc_vx = (inlier_count > 0) ? (inlier_sum / static_cast<double>(inlier_count)) : trimmed_mean;
  } else {
    enc_vx = trimmed_mean;
    if (excluded > max_excluded) excluded = max_excluded;
  }
  wheel_outliers = excluded;
  const double fl = wheel_mps[0], fr = wheel_mps[1];
  const double ml = wheel_mps[2], mr = wheel_mps[3];
  const double rl = wheel_mps[4], rr = wheel_mps[5];
  const double v_left = (fl + ml + rl) / 3.0;
  const double v_right = (fr + mr + rr) / 3.0;
  spread = std::max(std::max({fl, ml, rl}) - std::min({fl, ml, rl}),
                    std::max({fr, mr, rr}) - std::min({fr, mr, rr}));
  enc_wz = (std::isfinite(cfg.track_width_m) && cfg.track_width_m > 1e-3)
               ? ((v_right - v_left) / cfg.track_width_m)
               : 0.0;
  has_diff = true;
}

/// Wheel-slip detector: encoder spread / IMU mismatch with hysteresis covariance inflation.
class OdometrySlipDetector {
 public:
  bool Update(bool enc_fresh, bool has_enc_diff, double spread, double enc_wz, bool imu_fresh,
              double imu_wz_corr, double vx, double wz, double dt,
              const OdometryConfig& cfg) noexcept {
    if (!(enc_fresh && has_enc_diff)) {
      detected_ = false;
      cov_scale_ = 1.0;
      return false;
    }
    double expected_spread = 0.0;
    if (cfg.four_wheel_steering && std::isfinite(cfg.wheelbase_m) &&
        std::isfinite(cfg.track_width_m)) {
      const double half_l = 0.5 * std::max(cfg.wheelbase_m, 0.0);
      const double half_w = 0.5 * std::max(cfg.track_width_m, 0.0);
      const double corner_r = std::hypot(half_l, half_w);
      expected_spread = std::fabs(wz) * std::max(0.0, corner_r - half_w);
    }
    const double excess_spread = std::max(0.0, spread - expected_spread);
    const double spread_ratio =
        (std::isfinite(cfg.slip_wheel_spread_mps) && cfg.slip_wheel_spread_mps > 1e-6)
            ? (excess_spread / cfg.slip_wheel_spread_mps)
            : 0.0;
    const bool in_place_4ws_turn =
        cfg.four_wheel_steering && std::fabs(vx) < 0.05 && std::fabs(wz) > 0.15;
    const double wz_ratio =
        (!in_place_4ws_turn && imu_fresh && std::isfinite(cfg.slip_wz_mismatch_rad_s) &&
         cfg.slip_wz_mismatch_rad_s > 1e-6)
            ? (std::fabs(enc_wz - imu_wz_corr) / cfg.slip_wz_mismatch_rad_s)
            : 0.0;
    const double slip_metric = std::max(spread_ratio, wz_ratio);
    const double max_scale = (std::isfinite(cfg.slip_max_cov_scale) &&
                              cfg.slip_max_cov_scale >= 1.0)
                                 ? cfg.slip_max_cov_scale
                                 : 10.0;
    if (slip_metric > 1.0) {
      detected_ = true;
      const double target_scale = std::clamp(slip_metric * slip_metric, 1.0, max_scale);
      cov_scale_ = std::max(cov_scale_, target_scale);
    } else {
      detected_ = false;
      cov_scale_ = 1.0 + (cov_scale_ - 1.0) * std::exp(-3.0 * dt);
    }
    return detected_;
  }
  double cov_scale() const noexcept { return cov_scale_; }
  bool detected() const noexcept { return detected_; }

 private:
  bool detected_{false};
  double cov_scale_{1.0};
};

}  // namespace umeonigiri_serial_bridge
