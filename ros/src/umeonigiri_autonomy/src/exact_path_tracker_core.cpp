// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "exact_path_tracker_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace umeonigiri_autonomy {

ExactPathTrackerCore::ExactPathTrackerCore(const TrackerConfig& cfg) : cfg_(SanitizeTrackerConfig(cfg)) {}

void ExactPathTrackerCore::SetConfig(const TrackerConfig& cfg) {
  cfg_ = SanitizeTrackerConfig(cfg);
  if (samples_.size() >= 2) {
    RebuildVelocityProfile();
  }
}

TrackerCommand ExactPathTrackerCore::ComputeVelocity(
    const Pose2D& robot_pose,
    double dt_s,
    double meas_vx,
    double meas_wz) {
  TrackerCommand cmd;
  const std::size_t n = samples_.size();
  if (n < 2 || !std::isfinite(robot_pose.x) || !std::isfinite(robot_pose.y) ||
      !std::isfinite(robot_pose.yaw) || !std::isfinite(dt_s)) {
    OnControlAborted();
    return cmd;
  }
  const double dt = std::clamp(dt_s, 0.005, 0.2);
  UpdateSteerState(dt);

  // Arc-length-bounded local projection prevents jumping across legs on loops/switchbacks;
  // global search runs only on initial lock or genuine >1.0 m kidnapping/off-path loss.
  std::size_t raw_seg = 0;
  double raw_t = 0.0;
  double raw_d2 = 0.0;
  ProjectPose(robot_pose, last_seg_idx_, has_pose_progress_, raw_seg, raw_t, raw_d2);
  last_seg_idx_ = raw_seg;
  has_pose_progress_ = true;
  last_proj_x_ = samples_[raw_seg].x + raw_t * samples_[raw_seg].dx;
  last_proj_y_ = samples_[raw_seg].y + raw_t * samples_[raw_seg].dy;

  const PathSample& rp0 = samples_[raw_seg];
  const double raw_s = rp0.s + raw_t * rp0.seg_len;
  const double total_s = samples_.back().s;
  const double rem_dist = std::max(0.0, total_s - raw_s);
  const double gdx = samples_.back().x - robot_pose.x;
  const double gdy = samples_.back().y - robot_pose.y;
  const double goal_d2 = gdx * gdx + gdy * gdy;

  cmd.remaining_dist_m = rem_dist;

  const bool allow_in_place_rotate =
      (cfg_.min_turning_radius_m <= 1e-3) || cfg_.allow_in_place_rotation_with_min_radius;
  const bool check_goal_yaw =
      cfg_.goal_yaw_tolerance > 0.0 && cfg_.goal_yaw_tolerance < kPi &&
      allow_in_place_rotate;
  const bool in_goal_xy =
      goal_d2 <= cfg_.goal_xy_tolerance * cfg_.goal_xy_tolerance &&
      rem_dist <= cfg_.goal_xy_tolerance * 2.0;

  const double goal_exit_radius = std::max(0.15, 2.5 * cfg_.goal_xy_tolerance);
  if (rotating_to_goal_ && goal_d2 > goal_exit_radius * goal_exit_radius) {
    rotating_to_goal_ = false;
  }

  if (TryGoalYawAlignment(robot_pose, in_goal_xy, check_goal_yaw, dt, meas_vx, meas_wz, cmd)) {
    return cmd;
  }
  // Raw-pose error for telemetry and start-rotation state machine.
  const double raw_ref_x = rp0.x + raw_t * rp0.dx;
  const double raw_ref_y = rp0.y + raw_t * rp0.dy;
  const double raw_ref_yaw = WrapAngle(rp0.yaw + raw_t * rp0.dyaw);
  const double raw_dx = raw_ref_x - robot_pose.x;
  const double raw_dy = raw_ref_y - robot_pose.y;
  const double raw_cy = std::cos(robot_pose.yaw);
  const double raw_sy = std::sin(robot_pose.yaw);
  // If along-track distance is exhausted while still outside goal_xy_tolerance (lateral offset
  // or slight overshoot), steer directly toward the goal point instead of stalling at v_ref = 0.
  const bool terminal_approach = (rem_dist <= cfg_.goal_xy_tolerance);
  const double goal_dist = std::sqrt(goal_d2);
  // Detect arrival at a zero-velocity C0 interior kink vertex so we pivot cleanly onto the
  // outgoing leg instead of averaging incoming/outgoing tangents or swinging wide.
  const bool kink_at_p0 =
      (raw_seg > 0 && samples_[raw_seg].v_ref < 1e-4 &&
       (raw_t * samples_[raw_seg].seg_len) < 0.05);
  const bool kink_at_p1 =
      (raw_seg + 2 < n && samples_[raw_seg + 1].v_ref < 1e-4 &&
       ((1.0 - raw_t) * samples_[raw_seg].seg_len) < 0.05);
  const bool at_interior_kink =
      allow_in_place_rotate && !terminal_approach && (kink_at_p0 || kink_at_p1);
  double align_ref_yaw = terminal_approach ? std::atan2(gdy, gdx) : raw_ref_yaw;
  if (at_interior_kink) {
    const std::size_t kink_idx = kink_at_p0 ? raw_seg : (raw_seg + 1);
    align_ref_yaw = std::atan2(samples_[kink_idx].dy, samples_[kink_idx].dx);
  }
  if (cfg_.enable_bidirectional_terminal && goal_dist <= cfg_.terminal_max_reverse_m) {
    const double c = std::cos(robot_pose.yaw), sn = std::sin(robot_pose.yaw);
    const double ex = c * gdx + sn * gdy;
    const double ey = -sn * gdx + c * gdy;
    const double eyaw = WrapAngle(goal_yaw_ - robot_pose.yaw);
    if (ex < -0.001 && std::fabs(ey) < 0.025 && std::fabs(eyaw) < 0.30) {
      align_ref_yaw = robot_pose.yaw;
      rotating_to_start_ = false;
    }
  }
  const double raw_e_y = -raw_dx * raw_sy + raw_dy * raw_cy;
  const double raw_e_theta = WrapAngle(align_ref_yaw - robot_pose.yaw);

  cmd.cross_track_error_m = raw_e_y;
  cmd.heading_error_rad = raw_e_theta;

  // Require a wider heading error before stopping to pivot while already moving so
  // obstacle-avoidance replans curve smoothly instead of halting for small deflections.
  // Never command in-place rotation when a minimum turning radius constraint is active
  // unless counter-phase 4WS pivot capability is explicitly enabled.
  const double effective_enter_rad =
      at_interior_kink
          ? std::min(cfg_.start_rotate_enter_rad, 0.35)
          : ((prev_vx_ > 0.12) ? std::max(cfg_.start_rotate_enter_rad, 1.05)
                               : cfg_.start_rotate_enter_rad);
  if (!allow_in_place_rotate) {
    rotating_to_start_ = false;
  } else if (!rotating_to_start_ && std::abs(raw_e_theta) > effective_enter_rad) {
    rotating_to_start_ = true;
  } else if (rotating_to_start_ && std::abs(raw_e_theta) < cfg_.start_rotate_exit_rad) {
    rotating_to_start_ = false;
  }

  double target_vx = 0.0;
  double target_wz = 0.0;
  bool in_place_pivot = rotating_to_start_;

  if (rotating_to_start_) {
    cmd.rotating_to_start = true;
    target_vx = 0.0;
    lat_integral_ = 0.0;
    // Deceleration-bounded heading alignment prevents overshoot when exiting in-place spin.
    const double lag = std::clamp(cfg_.actuator_lag_s, 0.0, 0.25);
    const Pose2D pred_pose = PredictPoseWithLag(robot_pose, lag, meas_vx, meas_wz);
    const double e_th_pred = WrapAngle(align_ref_yaw - pred_pose.yaw);
    const double abs_e = std::abs(e_th_pred);
    const double w_brake = std::sqrt(2.0 * (0.70 * cfg_.max_angular_accel) * abs_e);
    const double w_mag = std::min({cfg_.start_rotate_vel, 2.8 * abs_e, w_brake});
    target_wz = std::copysign(w_mag, e_th_pred);
  } else if (terminal_approach) {
    ComputeTerminalApproach(dt, goal_dist, robot_pose, meas_vx, meas_wz,
                             allow_in_place_rotate, target_vx, target_wz, in_place_pivot);
  } else {
    // Smith-predictor forward pose rollout over actual recent commands cancels loop phase lag.
    const double lag = std::clamp(cfg_.actuator_lag_s, 0.0, 0.25);
    const Pose2D ctrl_pose = PredictPoseWithLag(robot_pose, lag, meas_vx, meas_wz);

    std::size_t seg = raw_seg;
    double t = raw_t;
    double d2 = raw_d2;
    if (lag > 1e-4) {
      ProjectPose(ctrl_pose, raw_seg, true, seg, t, d2);
    }

    const PathSample& p0 = samples_[seg];
    const PathSample& p1 = samples_[seg + 1];
    const double ref_x = p0.x + t * p0.dx;
    const double ref_y = p0.y + t * p0.dy;
    const double ref_s = p0.s + t * p0.seg_len;
    const double ref_yaw = WrapAngle(p0.yaw + t * p0.dyaw);
    const double ref_v = p0.v_ref + t * (p1.v_ref - p0.v_ref);

    // Path-frame Frenet cross-track error decouples lateral feedback from robot yaw jitter.
    const double dx = ref_x - ctrl_pose.x;
    const double dy = ref_y - ctrl_pose.y;
    const double rcy = std::cos(ref_yaw);
    const double rsy = std::sin(ref_yaw);
    const double e_lat = -dx * rsy + dy * rcy;
    const double e_theta = WrapAngle(ref_yaw - ctrl_pose.yaw);

    const double cos_scale = std::max(0.25, std::cos(e_theta));
    target_vx = ref_v * cos_scale;
    if (rem_dist > cfg_.goal_xy_tolerance) {
      // Taper minimum creep velocity inside the final 0.35 m or when braking into a C0 kink
      // while staying above the 4WS pivot threshold (0.01 m/s).
      const double min_floor = std::min(cfg_.min_linear_vel, 0.015);
      double terminal_min_v =
          (rem_dist < 0.35)
              ? std::min(cfg_.min_linear_vel, std::max(min_floor, 0.35 * rem_dist))
              : cfg_.min_linear_vel;
      if (ref_v < terminal_min_v) {
        terminal_min_v = std::max(min_floor, ref_v);
      }
      target_vx = std::max(target_vx, terminal_min_v);
    }
    target_vx = std::clamp(target_vx, 0.0, cfg_.max_linear_vel);

    const double max_dv_up = cfg_.max_linear_accel * dt;
    const double max_dv_dn = cfg_.max_linear_decel * dt;
    const double v_exec = std::clamp(target_vx, prev_vx_ - max_dv_dn, prev_vx_ + max_dv_up);

    // Curvature feedforward at half-step + optional steering lookahead (ctrl_pose already leads by lag).
    const double s_ff = std::min(
        total_s, ref_s + v_exec * (0.5 * dt) + cfg_.curvature_lookahead_m);
    const double kappa_ff = SampleCurvatureNear(seg, s_ff);
    const double dk_ds_ff = SampleDkDsNear(seg, s_ff);
    const double w_ff_lead = std::clamp(
        0.5 * dt * v_exec * v_exec * dk_ds_ff,
        -0.4 * cfg_.max_angular_vel, 0.4 * cfg_.max_angular_vel);
    const double w_ff = v_exec * kappa_ff + w_ff_lead;

    // Bounded Stanley/LOS approach heading with critical-damping lookahead and leaky integral
    // trim eliminates both steady-state lateral bias and limit-cycle weaving.
    const double k_y_cfg = std::max(0.5, cfg_.k_y);
    const double k_th_eff = std::clamp(cfg_.k_theta, 0.8, 15.0);
    const double zeta = std::max(0.85, cfg_.damping_ratio);
    const double v_eff = std::max(v_exec, 0.10);
    const double l_min = std::clamp(1.0 / k_y_cfg, 0.02, 0.45);
    const double l_damp = (4.0 * zeta * zeta * v_eff) / k_th_eff;
    const double l_cte = std::max(l_min, l_damp);

    // Never steer the approach heading past effective_enter_rad, or lateral convergence
    // at startup will repeatedly re-trigger rotating_to_start_ into a zero-progress limit cycle.
    double max_approach_rad = 0.96;  // ~55 deg
    if (allow_in_place_rotate) {
      max_approach_rad = std::min(
          max_approach_rad, std::max(0.10, effective_enter_rad - 0.10));
    }
    const double psi_approach = std::clamp(
        std::atan2(e_lat, l_cte) + lat_integral_, -max_approach_rad, max_approach_rad);
    // Use local path tangent ref_yaw (not lookahead theta) so heading FB does not double-count w_ff.
    const double theta_des = WrapAngle(ref_yaw + psi_approach);
    const double e_psi = WrapAngle(theta_des - ctrl_pose.yaw);

    const double raw_wz = w_ff + k_th_eff * e_psi;
    target_wz = raw_wz;
    target_vx = v_exec;

    // Enforce minimum turning radius constraint when configured (e.g. 6W 4WS real robot).
    bool wz_saturated = false;
    if (cfg_.min_turning_radius_m > 1e-3 && target_vx > 1e-4) {
      const double max_wz_radius = target_vx / cfg_.min_turning_radius_m;
      if (std::abs(target_wz) > max_wz_radius) {
        target_wz = std::copysign(max_wz_radius, target_wz);
        wz_saturated = true;
      }
    }

    if (std::abs(target_wz) > cfg_.max_angular_vel) {
      const double scale = cfg_.max_angular_vel / std::abs(target_wz);
      target_wz = std::copysign(cfg_.max_angular_vel, target_wz);
      // Preserve enough forward speed during startup/correction to stay above the 4WS pivot deadband.
      const double vx_floor = std::min(v_exec, std::min(cfg_.min_linear_vel, 0.02));
      target_vx = std::max(target_vx * scale, vx_floor);
      wz_saturated = true;
    }

    // Conditional-integration anti-windup: halt lateral integration while steering is saturated
    // in the same direction so curve exits do not overshoot from accumulated trim.
    const bool pushing_into_sat = wz_saturated && (e_lat * raw_wz > 0.0);
    if (cfg_.k_i_lat > 0.0 && cfg_.max_lat_integral_rad > 0.0 && v_exec > 0.05 &&
        std::abs(e_theta) < 0.6) {
      const double leak = std::exp(-0.06 * dt);
      if (pushing_into_sat) {
        lat_integral_ *= leak;
      } else {
        lat_integral_ = std::clamp(
            lat_integral_ * leak + cfg_.k_i_lat * e_lat * dt,
            -cfg_.max_lat_integral_rad, cfg_.max_lat_integral_rad);
      }
    } else if (v_exec <= 0.05) {
      lat_integral_ *= std::exp(-2.0 * dt);
    }
  }

  const bool hold_for_steer = SteeringAlignHold(dt, target_vx, target_wz);
  if (hold_for_steer) {
    target_vx = 0.0;
  }
  SlewAndClampCommand(dt, in_place_pivot, target_vx, target_wz, cmd);
  if (hold_for_steer) {
    cmd.vx = 0.0;
  }
  return cmd;
}}  // namespace umeonigiri_autonomy
