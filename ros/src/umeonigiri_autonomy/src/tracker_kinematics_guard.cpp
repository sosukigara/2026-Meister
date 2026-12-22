// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "exact_path_tracker_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace umeonigiri_autonomy {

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
  for (std::size_t k = slice_n; k > 0; --k) {
    const CommandRecord& rec = slice[k - 1];
    const double mid_yaw = pred.yaw + 0.5 * rec.wz * rec.dt;
    pred.x += rec.vx * std::cos(mid_yaw) * rec.dt;
    pred.y += rec.vx * std::sin(mid_yaw) * rec.dt;
    pred.yaw = WrapAngle(pred.yaw + rec.wz * rec.dt);
  }
  return pred;
}

double ExactPathTrackerCore::SampleYawNear(std::size_t hint_seg, double s_query) const {
  const std::size_t last = samples_.size() - 1;
  if (s_query <= samples_[0].s) {
    return samples_[0].yaw;
  }
  if (s_query >= samples_[last].s) {
    return samples_[last].yaw;
  }
  std::size_t seg = (hint_seg < last) ? hint_seg : (last - 1);
  while (seg + 1 < last && samples_[seg + 1].s < s_query) {
    ++seg;
  }
  while (seg > 0 && samples_[seg].s > s_query) {
    --seg;
  }
  const PathSample& p0 = samples_[seg];
  const double t = std::clamp((s_query - p0.s) * p0.inv_seg_len, 0.0, 1.0);
  return WrapAngle(p0.yaw + t * p0.dyaw);
}

double ExactPathTrackerCore::SampleCurvatureNear(std::size_t hint_seg, double s_query) const {
  const std::size_t last = samples_.size() - 1;
  if (s_query <= samples_[0].s) {
    return samples_[0].curvature;
  }
  if (s_query >= samples_[last].s) {
    return samples_[last].curvature;
  }
  std::size_t seg = (hint_seg < last) ? hint_seg : (last - 1);
  while (seg + 1 < last && samples_[seg + 1].s < s_query) {
    ++seg;
  }
  while (seg > 0 && samples_[seg].s > s_query) {
    --seg;
  }
  const PathSample& p0 = samples_[seg];
  const PathSample& p1 = samples_[seg + 1];
  const double t = std::clamp((s_query - p0.s) * p0.inv_seg_len, 0.0, 1.0);
  return p0.curvature + t * (p1.curvature - p0.curvature);
}

double ExactPathTrackerCore::SampleDkDsNear(std::size_t hint_seg, double s_query) const {
  const std::size_t last = samples_.size() - 1;
  if (s_query <= samples_[0].s) {
    return samples_[0].dk_ds;
  }
  if (s_query >= samples_[last].s) {
    return samples_[last].dk_ds;
  }
  std::size_t seg = (hint_seg < last) ? hint_seg : (last - 1);
  while (seg + 1 < last && samples_[seg + 1].s < s_query) {
    ++seg;
  }
  while (seg > 0 && samples_[seg].s > s_query) {
    --seg;
  }
  const PathSample& p0 = samples_[seg];
  const PathSample& p1 = samples_[seg + 1];
  const double t = std::clamp((s_query - p0.s) * p0.inv_seg_len, 0.0, 1.0);
  return p0.dk_ds + t * (p1.dk_ds - p0.dk_ds);
}

void ExactPathTrackerCore::ProjectPose(const Pose2D& p, std::size_t hint,
                                       bool allow_local_window, std::size_t& best_seg,
                                       double& best_t, double& best_d2) const {
  const std::size_t n = samples_.size();
  auto search_range = [&](std::size_t lo, std::size_t hi) {
      best_d2 = std::numeric_limits<double>::infinity();
      best_seg = lo;
      best_t = 0.0;
      const double rx = p.x;
      const double ry = p.y;
      for (std::size_t i = lo; i < hi; ++i) {
        const PathSample& s = samples_[i];
        const double ux = rx - s.x;
        const double uy = ry - s.y;
        double t = (ux * s.dx + uy * s.dy) * s.inv_l2;
        if (t < 0.0) t = 0.0;
        else if (t > 1.0) t = 1.0;
        const double ex = ux - t * s.dx;
        const double ey = uy - t * s.dy;
        const double d2 = ex * ex + ey * ey;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_seg = i;
          best_t = t;
        }
      }
    };
    const std::size_t max_seg = n - 1;
    if (!allow_local_window) {
      search_range(0, max_seg);
      return;
    }
    const std::size_t safe_hint = std::min(hint, max_seg - 1);
    const double s_hint = samples_[safe_hint].s;
    const double s_lo = std::max(0.0, s_hint - 0.35);
    const double s_hi = s_hint + 1.50;
    std::size_t win_lo = safe_hint;
    while (win_lo > 0 && samples_[win_lo].s > s_lo) {
      --win_lo;
    }
    std::size_t win_hi = safe_hint + 1;
    while (win_hi < max_seg && samples_[win_hi].s < s_hi) {
      ++win_hi;
    }
    search_range(win_lo, win_hi);
    if (best_d2 > 1.0) {
      search_range(0, max_seg);
    }
}

bool ExactPathTrackerCore::TryGoalYawAlignment(
    const Pose2D& robot_pose, bool in_goal_xy, bool check_goal_yaw, double dt,
    double meas_vx, double meas_wz, TrackerCommand& cmd) {
  if (!(in_goal_xy || (check_goal_yaw && rotating_to_goal_))) {
    return false;
  }
  if (!check_goal_yaw) {
      cmd.goal_reached = true;
      cmd.vx = 0.0;
      cmd.wz = 0.0;
      prev_vx_ = 0.0;
      prev_wz_ = 0.0;
      cmd_hist_head_ = 0;
      cmd_hist_count_ = 0;
      return true;
    }

    const double raw_goal_yaw_err = WrapAngle(goal_yaw_ - robot_pose.yaw);
    cmd.heading_error_rad = raw_goal_yaw_err;
    if (std::abs(raw_goal_yaw_err) <= cfg_.goal_yaw_tolerance) {
      rotating_to_goal_ = false;
      if (in_goal_xy) {
        cmd.goal_reached = true;
        cmd.vx = 0.0;
        cmd.wz = 0.0;
        prev_vx_ = 0.0;
        prev_wz_ = 0.0;
        cmd_hist_head_ = 0;
        cmd_hist_count_ = 0;
        return true;
      }
      // Yaw aligned while inside the exit radius but outside the XY goal tolerance:
      // fall through to path tracking / terminal approach to drive back into tolerance.
    } else {
      rotating_to_goal_ = true;
      cmd.rotating_to_goal = true;
      const double lag = std::clamp(cfg_.actuator_lag_s, 0.0, 0.25);
      const Pose2D pred_pose = PredictPoseWithLag(robot_pose, lag, meas_vx, meas_wz);
      const double e_th_pred = WrapAngle(goal_yaw_ - pred_pose.yaw);
      const double abs_e = std::abs(e_th_pred);
      const double w_brake = std::sqrt(2.0 * (0.70 * cfg_.max_angular_accel) * abs_e);
      double w_mag = std::min({cfg_.start_rotate_vel, 3.5 * abs_e, w_brake});
      if (e_th_pred * raw_goal_yaw_err > 0.0 && abs_e > 0.5 * cfg_.goal_yaw_tolerance) {
        w_mag = std::max(w_mag, std::min(0.05, cfg_.start_rotate_vel));
      }
      const double target_wz_goal = std::copysign(w_mag, e_th_pred);
      const double max_dv_dn = cfg_.max_linear_decel * dt;
      const double max_dw = cfg_.max_angular_accel * dt;
      const double vx_cmd = std::clamp(0.0, prev_vx_ - max_dv_dn, prev_vx_ + cfg_.max_linear_accel * dt);
      const double wz_cmd = std::clamp(target_wz_goal, prev_wz_ - max_dw, prev_wz_ + max_dw);
      prev_vx_ = vx_cmd;
      prev_wz_ = wz_cmd;
      RecordCommand(dt, vx_cmd, wz_cmd);
      cmd.vx = vx_cmd;
      cmd.wz = wz_cmd;
      return true;
    }
  return false;
}

void ExactPathTrackerCore::ComputeTerminalApproach(
    double dt, double goal_dist, const Pose2D& robot_pose, double meas_vx, double meas_wz,
    bool allow_in_place_rotate, double& target_vx, double& target_wz, bool& in_place_pivot) {
    const double lag = std::clamp(cfg_.actuator_lag_s, 0.0, 0.25);
    const Pose2D ctrl_pose = PredictPoseWithLag(robot_pose, lag, meas_vx, meas_wz);
    const double goal_bearing = std::atan2(samples_.back().y - ctrl_pose.y,
                                           samples_.back().x - ctrl_pose.x);
    const double e_psi = WrapAngle(goal_bearing - ctrl_pose.yaw);
    lat_integral_ *= std::exp(-2.0 * dt);
    if (allow_in_place_rotate && std::abs(e_psi) > 0.20) {
      // Pivot toward the goal first when off-axis at the end of the path so min_turning_radius_m
      // cannot trap the robot in a wide orbit around the goal point.
      in_place_pivot = true;
      target_vx = 0.0;
      const double abs_e = std::abs(e_psi);
      const double w_brake = std::sqrt(2.0 * (0.70 * cfg_.max_angular_accel) * abs_e);
      const double w_mag = std::min({cfg_.start_rotate_vel, 3.0 * abs_e, w_brake});
      target_wz = std::copysign(w_mag, e_psi);
    } else {
      const double cos_scale = std::max(0.50, std::cos(e_psi));
      const double cap_v = (cfg_.min_linear_vel > 0.0) ? cfg_.min_linear_vel : cfg_.max_linear_vel;
      // Keep creep speed strictly above serial_bridge kEpsilonVx (0.01 m/s) so 4WS does not
      // flip to zero-radius pivot mode mid-approach.
      const double floor_v = std::min(cap_v, 0.015);
      const double creep_v = std::min(cap_v, std::max(floor_v, 0.60 * goal_dist));
      target_vx = std::clamp(creep_v * cos_scale, floor_v, cfg_.max_linear_vel);
      const double max_dv_up = cfg_.max_linear_accel * dt;
      const double max_dv_dn = cfg_.max_linear_decel * dt;
      const double v_exec = std::clamp(target_vx, prev_vx_ - max_dv_dn, prev_vx_ + max_dv_up);
      const double k_th_eff = std::clamp(cfg_.k_theta, 0.8, 15.0);
      target_wz = std::clamp(k_th_eff * e_psi, -cfg_.max_angular_vel, cfg_.max_angular_vel);
      target_vx = v_exec;
    }
}

void ExactPathTrackerCore::SlewAndClampCommand(double dt, bool in_place_pivot,
                                               double target_vx, double target_wz,
                                               TrackerCommand& cmd) {
  const double max_dv_up = cfg_.max_linear_accel * dt;
  const double max_dv_dn = cfg_.max_linear_decel * dt;
  const double max_dw = cfg_.max_angular_accel * dt;

  const double vx_cmd = std::clamp(target_vx, prev_vx_ - max_dv_dn, prev_vx_ + max_dv_up);
  double wz_cmd = std::clamp(target_wz, prev_wz_ - max_dw, prev_wz_ + max_dw);
  if ((!in_place_pivot || std::abs(vx_cmd) > 0.01) && cfg_.min_turning_radius_m > 1e-3) {
    const double max_wz_radius = std::max(0.0, vx_cmd) / cfg_.min_turning_radius_m;
    if (std::abs(wz_cmd) > max_wz_radius) {
      wz_cmd = std::copysign(max_wz_radius, wz_cmd);
      // Bleed lateral integrator when post-slew radius clamping saturates steering.
      lat_integral_ *= std::exp(-2.0 * dt);
    }
  }

  prev_vx_ = vx_cmd;
  prev_wz_ = wz_cmd;
  RecordCommand(dt, vx_cmd, wz_cmd);
  cmd.vx = vx_cmd;
  cmd.wz = wz_cmd;
}

}  // namespace umeonigiri_autonomy
