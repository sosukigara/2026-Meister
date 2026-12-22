// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "exact_path_tracker_internal.hpp"

#include <algorithm>
#include <cmath>

namespace umeonigiri_autonomy {

void ExactPathTrackerCore::UpdateSteerState(double dt) {
  if (steer_meas_valid_) {
    steer_state_rad_ = steer_meas_rad_;
    steer_dynamics_active_ = true;
  } else if (steer_dynamics_active_ && dt > 0.0) {
    const double L = std::max(cfg_.wheelbase_m, 0.05);
    if (std::abs(prev_vx_) > 0.05) {
      const double target = std::clamp(std::atan(0.5 * L * prev_wz_ / prev_vx_), -0.6, 0.6);
      const double tau = std::max(0.005, cfg_.steer_time_constant_s);
      const double rate = std::max(0.05, cfg_.max_steer_rate_rad_s);
      steer_state_rad_ = std::clamp(
          steer_state_rad_ + std::clamp((target - steer_state_rad_) / tau * dt,
                                        -rate * dt, rate * dt),
          -0.6, 0.6);
    }
  }

}

bool ExactPathTrackerCore::SteeringAlignHold(double dt, double target_vx, double target_wz) {
  bool hold_for_steer = false;
  if (steer_dynamics_active_ && cfg_.steer_align_timeout_s > 0.0) {
    double delta_cmd = 0.0;
    if (std::abs(target_vx) > 1e-3) {
      delta_cmd = std::clamp(
          std::atan(0.5 * cfg_.wheelbase_m * target_wz / target_vx), -0.6, 0.6);
    } else if (std::abs(target_wz) > 0.05) {
      delta_cmd = std::copysign(0.5, target_wz);
    }
    const bool direction_change =
        (prev_vx_ > 0.005 && target_vx < -0.005) || (prev_vx_ < -0.005 && target_vx > 0.005);
    const bool from_stop = std::abs(prev_vx_) < 0.005 && std::abs(target_vx) >= 0.005;
    const bool large_change = std::abs(target_vx) >= 0.005 &&
                              std::abs(delta_cmd - steer_state_rad_) >
                                  cfg_.steer_align_tolerance_rad;
    const bool transition = direction_change || from_stop || large_change;
    if (transition && std::abs(delta_cmd - steer_state_rad_) >
                          cfg_.steer_align_tolerance_rad &&
        steer_align_timer_s_ < cfg_.steer_align_timeout_s) {
      hold_for_steer = true;
      steer_aligning_ = true;
      steer_align_timer_s_ += dt;
    } else if (steer_aligning_) {
      steer_aligning_ = false;
      steer_align_timer_s_ = 0.0;
    }
    if (hold_for_steer) {
      target_vx = 0.0;
    }
  }
  return hold_for_steer;
}

void ExactPathTrackerCore::SetSteerAngleMeasurementRad(double delta_rad) {
  if (std::isfinite(delta_rad) && std::fabs(delta_rad) <= 1.2) {
    steer_meas_rad_ = delta_rad;
    steer_meas_valid_ = true;
  } else {
    steer_meas_valid_ = false;
  }
}

Pose2D ExactPathTrackerCore::PredictPoseWithLag(
    const Pose2D& robot_pose, double lag_s, double meas_vx, double meas_wz) const {
  Pose2D pred = robot_pose;
  if (lag_s <= 1e-4) {
    return pred;
  }
  // Collect the most recent commands spanning lag_s and integrate chronologically.
  CommandRecord slice[kCmdHistoryCap];
  std::size_t slice_n = 0;
  double rem = lag_s;
  for (std::size_t k = 0; k < cmd_hist_count_ && rem > 1e-6; ++k) {
    const std::size_t idx = (cmd_hist_head_ + kCmdHistoryCap - 1 - k) % kCmdHistoryCap;
    const CommandRecord& rec = cmd_history_[idx];
    const double step_dt = std::min(rem, rec.dt);
    slice[slice_n++] = {step_dt, rec.vx, rec.wz};
    rem -= step_dt;
  }
  if (rem > 1e-6) {
    const double vx_fb = std::isfinite(meas_vx) ? meas_vx : prev_vx_;
    const double wz_fb = std::isfinite(meas_wz) ? meas_wz : prev_wz_;
    const double mid_yaw = pred.yaw + 0.5 * wz_fb * rem;
    pred.x += vx_fb * std::cos(mid_yaw) * rem;
    pred.y += vx_fb * std::sin(mid_yaw) * rem;
    pred.yaw = WrapAngle(pred.yaw + wz_fb * rem);
  }
  double delta = steer_state_rad_;
  const double L = std::max(cfg_.wheelbase_m, 0.05);
  for (std::size_t k = slice_n; k > 0; --k) {
    const CommandRecord& rec = slice[k - 1];
    double wz_eff = rec.wz;
    if (steer_dynamics_active_ && std::abs(rec.vx) > 0.05) {
      const double target = std::clamp(std::atan(0.5 * L * rec.wz / rec.vx), -0.6, 0.6);
      const double tau = std::max(0.005, cfg_.steer_time_constant_s);
      const double rate = std::max(0.05, cfg_.max_steer_rate_rad_s);
      const double step = std::clamp((target - delta) / tau * rec.dt,
                                     -rate * rec.dt, rate * rec.dt);
      delta = std::clamp(delta + step, -0.6, 0.6);
      wz_eff = (2.0 * rec.vx / L) * std::tan(delta);
    }
    const double mid_yaw = pred.yaw + 0.5 * wz_eff * rec.dt;
    pred.x += rec.vx * std::cos(mid_yaw) * rec.dt;
    pred.y += rec.vx * std::sin(mid_yaw) * rec.dt;
    pred.yaw = WrapAngle(pred.yaw + wz_eff * rec.dt);
  }
  return pred;
}

}  // namespace umeonigiri_autonomy
