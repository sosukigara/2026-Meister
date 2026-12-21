// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace umeonigiri_autonomy {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

inline double WrapAngle(double a) {
  if (a > kPi) {
    a -= kTwoPi;
    if (a > kPi) a = std::remainder(a, kTwoPi);
  } else if (a < -kPi) {
    a += kTwoPi;
    if (a < -kPi) a = std::remainder(a, kTwoPi);
  }
  return a;
}

}  // namespace

namespace {

TrackerConfig SanitizeConfig(TrackerConfig cfg) {
  auto finite_or = [](double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
  };
  cfg.max_linear_vel = std::max(0.0, finite_or(cfg.max_linear_vel, 0.50));
  cfg.min_linear_vel = std::clamp(finite_or(cfg.min_linear_vel, 0.08), 0.0, cfg.max_linear_vel);
  cfg.max_angular_vel = std::max(1e-3, finite_or(cfg.max_angular_vel, 1.40));
  cfg.max_linear_accel = std::max(1e-3, finite_or(cfg.max_linear_accel, 0.90));
  cfg.max_linear_decel = std::max(1e-3, finite_or(cfg.max_linear_decel, 1.10));
  cfg.max_angular_accel = std::max(1e-3, finite_or(cfg.max_angular_accel, 2.40));
  cfg.max_lateral_accel = std::max(1e-3, finite_or(cfg.max_lateral_accel, 0.45));
  cfg.k_y = std::max(0.1, finite_or(cfg.k_y, 12.0));
  cfg.k_theta = std::max(0.1, finite_or(cfg.k_theta, 4.2));
  cfg.k_i_lat = std::max(0.0, finite_or(cfg.k_i_lat, 0.55));
  cfg.max_lat_integral_rad = std::max(0.0, finite_or(cfg.max_lat_integral_rad, 0.18));
  cfg.damping_ratio = std::max(0.5, finite_or(cfg.damping_ratio, 1.00));
  cfg.actuator_lag_s = std::clamp(finite_or(cfg.actuator_lag_s, 0.08), 0.0, 0.25);
  cfg.curvature_lookahead_m = std::max(0.0, finite_or(cfg.curvature_lookahead_m, 0.0));
  cfg.min_turning_radius_m = std::max(0.0, finite_or(cfg.min_turning_radius_m, 0.0));
  cfg.max_steer_rate_rad_s = std::max(0.05, finite_or(cfg.max_steer_rate_rad_s, 2.2));
  cfg.steer_align_tolerance_rad =
      std::max(0.005, finite_or(cfg.steer_align_tolerance_rad, 0.10));
  cfg.steer_align_timeout_s =
      std::max(0.0, finite_or(cfg.steer_align_timeout_s, 0.6));
  cfg.start_rotate_enter_rad = std::max(0.05, finite_or(cfg.start_rotate_enter_rad, 1.15));
  cfg.start_rotate_exit_rad = std::clamp(finite_or(cfg.start_rotate_exit_rad, 0.10), 0.01,
                                         cfg.start_rotate_enter_rad);
  const double min_rotate_vel = std::min(0.05, cfg.max_angular_vel);
  cfg.start_rotate_vel =
      std::clamp(finite_or(cfg.start_rotate_vel, 1.00), min_rotate_vel, cfg.max_angular_vel);
  cfg.goal_xy_tolerance = std::max(0.005, finite_or(cfg.goal_xy_tolerance, 0.12));
  cfg.goal_yaw_tolerance = std::max(0.0, finite_or(cfg.goal_yaw_tolerance, 3.15));
  return cfg;
}

}  // namespace

ExactPathTrackerCore::ExactPathTrackerCore(const TrackerConfig& cfg) : cfg_(SanitizeConfig(cfg)) {}

void ExactPathTrackerCore::SetConfig(const TrackerConfig& cfg) {
  cfg_ = SanitizeConfig(cfg);
  if (samples_.size() >= 2) {
    RebuildVelocityProfile();
  }
}

void ExactPathTrackerCore::Reset() {
  last_seg_idx_ = 0;
  has_pose_progress_ = false;
  last_proj_x_ = 0.0;
  last_proj_y_ = 0.0;
  rotating_to_start_ = false;
  rotating_to_goal_ = false;
  goal_yaw_ = 0.0;
  prev_vx_ = 0.0;
  prev_wz_ = 0.0;
  lat_integral_ = 0.0;
  cmd_hist_head_ = 0;
  cmd_hist_count_ = 0;
}

void ExactPathTrackerCore::OverrideLastCommand(double vx, double wz) {
  if (!std::isfinite(vx) || !std::isfinite(wz)) {
    OnControlAborted();
    return;
  }
  prev_vx_ = vx;
  prev_wz_ = wz;
  if (cmd_hist_count_ > 0) {
    const std::size_t last_idx = (cmd_hist_head_ + kCmdHistoryCap - 1) % kCmdHistoryCap;
    cmd_history_[last_idx].vx = vx;
    cmd_history_[last_idx].wz = wz;
  }
}

void ExactPathTrackerCore::OnControlAborted() {
  prev_vx_ = 0.0;
  prev_wz_ = 0.0;
  cmd_hist_head_ = 0;
  cmd_hist_count_ = 0;
}

void ExactPathTrackerCore::RecordCommand(double dt, double vx, double wz) {
  cmd_history_[cmd_hist_head_] = {dt, vx, wz};
  cmd_hist_head_ = (cmd_hist_head_ + 1) % kCmdHistoryCap;
  if (cmd_hist_count_ < kCmdHistoryCap) {
    ++cmd_hist_count_;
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
  for (std::size_t k = slice_n; k > 0; --k) {
    const CommandRecord& rec = slice[k - 1];
    const double mid_yaw = pred.yaw + 0.5 * rec.wz * rec.dt;
    pred.x += rec.vx * std::cos(mid_yaw) * rec.dt;
    pred.y += rec.vx * std::sin(mid_yaw) * rec.dt;
    pred.yaw = WrapAngle(pred.yaw + rec.wz * rec.dt);
  }
  return pred;
}

void ExactPathTrackerCore::SetPath(const std::vector<Point2D>& path, double goal_yaw) {
  // Preserve rotation states when Nav2 periodically replans for the same goal.
  const bool had_prev = !samples_.empty();
  const Point2D prev_end = had_prev ? Point2D{samples_.back().x, samples_.back().y} : Point2D{};
  const double prev_goal_yaw = goal_yaw_;
  samples_.clear();
  last_seg_idx_ = 0;

  if (path.size() < 2) {
    rotating_to_start_ = false;
    rotating_to_goal_ = false;
    lat_integral_ = 0.0;
    OnControlAborted();
    return;
  }

  samples_.reserve(path.size());
  for (const auto& pt : path) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
      continue;
    }
    if (samples_.empty()) {
      samples_.push_back({pt.x, pt.y, 0.0, 0.0, 0.0, 0.0, 0.0,
                          0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
      continue;
    }
    const double dx = pt.x - samples_.back().x;
    const double dy = pt.y - samples_.back().y;
    const double l2 = dx * dx + dy * dy;
    if (l2 > 1e-8) {
      const double len = std::sqrt(l2);
      auto& prev = samples_.back();
      prev.dx = dx;
      prev.dy = dy;
      prev.inv_l2 = 1.0 / l2;
      prev.seg_len = len;
      prev.inv_seg_len = 1.0 / len;
      samples_.push_back({pt.x, pt.y, prev.s + len, 0.0, 0.0, 0.0, 0.0,
                          0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    }
  }
  const std::size_t n = samples_.size();
  if (n < 2) {
    samples_.clear();
    rotating_to_start_ = false;
    rotating_to_goal_ = false;
    lat_integral_ = 0.0;
    OnControlAborted();
    return;
  }

  const bool same_goal =
      had_prev &&
      std::hypot(samples_.back().x - prev_end.x, samples_.back().y - prev_end.y) < 0.08;
  if (!same_goal) {
    rotating_to_start_ = false;
    rotating_to_goal_ = false;
    lat_integral_ = 0.0;
    has_pose_progress_ = false;
  } else if (has_pose_progress_) {
    // Re-anchor segment hint near previous progress so replans do not jump to a different leg.
    double best_d2 = std::numeric_limits<double>::infinity();
    std::size_t best_seg = 0;
    for (std::size_t i = 0; i + 1 < n; ++i) {
      const PathSample& s = samples_[i];
      const double ux = last_proj_x_ - s.x;
      const double uy = last_proj_y_ - s.y;
      const double t = std::clamp((ux * s.dx + uy * s.dy) * s.inv_l2, 0.0, 1.0);
      const double ex = ux - t * s.dx;
      const double ey = uy - t * s.dy;
      const double d2 = ex * ex + ey * ey;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_seg = i;
      }
    }
    if (best_d2 < 0.50 * 0.50) {
      last_seg_idx_ = best_seg;
    } else {
      has_pose_progress_ = false;
    }
  }

  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t i0 = (i == 0) ? 0 : i - 1;
    const std::size_t i1 = (i + 1 < n) ? i + 1 : n - 1;
    samples_[i].yaw = std::atan2(samples_[i1].y - samples_[i0].y,
                                 samples_[i1].x - samples_[i0].x);
  }
  for (std::size_t i = 0; i + 1 < n; ++i) {
    samples_[i].dyaw = WrapAngle(samples_[i + 1].yaw - samples_[i].yaw);
  }
  goal_yaw_ = std::isfinite(goal_yaw) ? WrapAngle(goal_yaw) : samples_.back().yaw;
  if (same_goal && std::abs(WrapAngle(goal_yaw_ - prev_goal_yaw)) > 0.08) {
    rotating_to_goal_ = false;
  }

  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double ax = samples_[i - 1].dx;
    const double ay = samples_[i - 1].dy;
    const double bx = samples_[i].dx;
    const double by = samples_[i].dy;
    const double cx = ax + bx;
    const double cy = ay + by;
    const double denom = samples_[i - 1].seg_len * samples_[i].seg_len * std::sqrt(cx * cx + cy * cy);
    if (denom > 1e-9) {
      const double signed_cross2 = 2.0 * (ax * by - ay * bx);
      samples_[i].curvature = std::clamp(signed_cross2 / denom, -8.0, 8.0);
    }
  }
  if (n >= 3) {
    samples_.front().curvature = samples_[1].curvature;
    samples_.back().curvature = samples_[n - 2].curvature;
  }
  // Zero-phase [0.25, 0.5, 0.25] binomial smoothing removes polyline quantization noise in dk/ds.
  if (n >= 5) {
    curvature_scratch_.resize(n);
    curvature_scratch_[0] = samples_[0].curvature;
    curvature_scratch_[n - 1] = samples_[n - 1].curvature;
    for (std::size_t i = 1; i + 1 < n; ++i) {
      curvature_scratch_[i] = 0.25 * samples_[i - 1].curvature +
                              0.50 * samples_[i].curvature +
                              0.25 * samples_[i + 1].curvature;
    }
    for (std::size_t i = 1; i + 1 < n; ++i) {
      samples_[i].curvature = curvature_scratch_[i];
    }
  }

  // Precompute central-difference curvature derivative dk/ds with zero-phase smoothing so the
  // hot control loop uses noise-free O(1) interpolation instead of step-noisy forward differences.
  if (n >= 3) {
    for (std::size_t i = 1; i + 1 < n; ++i) {
      const double ds_span = samples_[i + 1].s - samples_[i - 1].s;
      if (ds_span > 1e-6) {
        samples_[i].dk_ds = (samples_[i + 1].curvature - samples_[i - 1].curvature) / ds_span;
      }
    }
    samples_.front().dk_ds = samples_[1].dk_ds;
    samples_.back().dk_ds = samples_[n - 2].dk_ds;
    if (n >= 5) {
      curvature_scratch_.resize(n);
      curvature_scratch_[0] = samples_[0].dk_ds;
      curvature_scratch_[n - 1] = samples_[n - 1].dk_ds;
      for (std::size_t i = 1; i + 1 < n; ++i) {
        curvature_scratch_[i] = 0.25 * samples_[i - 1].dk_ds +
                                0.50 * samples_[i].dk_ds +
                                0.25 * samples_[i + 1].dk_ds;
      }
      for (std::size_t i = 1; i + 1 < n; ++i) {
        samples_[i].dk_ds = curvature_scratch_[i];
      }
    }
  }

  RebuildVelocityProfile();
}

void ExactPathTrackerCore::RebuildVelocityProfile() {
  const std::size_t n = samples_.size();
  if (n < 2) {
    return;
  }
  const double eff_min_v = std::min(cfg_.min_linear_vel, cfg_.max_linear_vel);
  const double max_kin_kappa =
      (cfg_.min_turning_radius_m > 1e-3) ? (1.0 / cfg_.min_turning_radius_m) : 0.0;
  // Curvature + angular-acceleration feasible velocity profile (forward + backward pass).
  for (std::size_t i = 0; i < n; ++i) {
    const double ak = std::abs(samples_[i].curvature);
    double v_cap = cfg_.max_linear_vel;
    if (ak > 1e-4) {
      v_cap = std::min(v_cap, std::sqrt(cfg_.max_lateral_accel / ak));
      v_cap = std::min(v_cap, (0.85 * cfg_.max_angular_vel) / ak);
      if (max_kin_kappa > 0.0 && ak > max_kin_kappa) {
        v_cap = std::min(v_cap, cfg_.max_linear_vel * (max_kin_kappa / ak));
      }
    }
    const double dk_ds = std::abs(samples_[i].dk_ds);
    if (dk_ds > 1e-3) {
      v_cap = std::min(v_cap, std::sqrt((0.85 * cfg_.max_angular_accel) / dk_ds));
      // STS3235 steering-rate feasibility: delta = atan((L/2)*kappa),
      // delta_dot = (L/2)*dk_ds*v / (1 + (L/2)^2*kappa^2) <= max_steer_rate_rad_s.
      const double half_l = 0.5 * 0.6075;
      const double denom = half_l * dk_ds + 1e-9;
      const double v_steer = cfg_.max_steer_rate_rad_s * (1.0 + half_l * half_l * ak * ak) / denom;
      v_cap = std::min(v_cap, v_steer);
    }
    samples_[i].v_ref = std::min(cfg_.max_linear_vel, std::max(eff_min_v, v_cap));
  }
  // Brake smoothly to a stop at sharp C0 interior kinks (e.g. NavigateThroughPoses stitched
  // waypoints or unfilleted tight corners) so in-place 4WS pivot aligns before the next leg.
  if ((cfg_.min_turning_radius_m <= 1e-3) || cfg_.allow_in_place_rotation_with_min_radius) {
    for (std::size_t i = 1; i + 1 < n; ++i) {
      const double yaw_in = std::atan2(samples_[i - 1].dy, samples_[i - 1].dx);
      const double yaw_out = std::atan2(samples_[i].dy, samples_[i].dx);
      const double seg_turn = std::abs(WrapAngle(yaw_out - yaw_in));
      if (seg_turn > 0.45) {
        samples_[i].v_ref = 0.0;
      }
    }
  }
  samples_.back().v_ref = 0.0;

  const double two_decel = 2.0 * cfg_.max_linear_decel;
  for (std::size_t i = n - 1; i > 0; --i) {
    const double ds = samples_[i - 1].seg_len;
    const double v_next = samples_[i].v_ref;
    const double v_allow = std::sqrt(v_next * v_next + two_decel * ds);
    if (v_allow < samples_[i - 1].v_ref) {
      samples_[i - 1].v_ref = v_allow;
    }
  }

  const double v0 = (prev_vx_ > 1e-4)
                        ? std::max(eff_min_v, std::min(prev_vx_, samples_.front().v_ref))
                        : samples_.front().v_ref;
  samples_.front().v_ref = std::min(samples_.front().v_ref, std::max(v0, eff_min_v));
  const double two_accel = 2.0 * cfg_.max_linear_accel;
  for (std::size_t i = 1; i < n; ++i) {
    const double ds = samples_[i - 1].seg_len;
    const double v_prev = samples_[i - 1].v_ref;
    const double v_allow = std::sqrt(v_prev * v_prev + two_accel * ds);
    if (v_allow < samples_[i].v_ref) {
      samples_[i].v_ref = v_allow;
    }
  }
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

  // Arc-length-bounded local projection prevents jumping across legs on loops/switchbacks;
  // global search runs only on initial lock or genuine >1.0 m kidnapping/off-path loss.
  auto project_pose = [&](const Pose2D& p, std::size_t hint, bool allow_local_window,
                          std::size_t& best_seg, double& best_t, double& best_d2) {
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
  };

  std::size_t raw_seg = 0;
  double raw_t = 0.0;
  double raw_d2 = 0.0;
  project_pose(robot_pose, last_seg_idx_, has_pose_progress_, raw_seg, raw_t, raw_d2);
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

  if (in_goal_xy || (check_goal_yaw && rotating_to_goal_)) {
    if (!check_goal_yaw) {
      cmd.goal_reached = true;
      cmd.vx = 0.0;
      cmd.wz = 0.0;
      prev_vx_ = 0.0;
      prev_wz_ = 0.0;
      cmd_hist_head_ = 0;
      cmd_hist_count_ = 0;
      return cmd;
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
        return cmd;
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
      return cmd;
    }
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
  } else {
    // Smith-predictor forward pose rollout over actual recent commands cancels loop phase lag.
    const double lag = std::clamp(cfg_.actuator_lag_s, 0.0, 0.25);
    const Pose2D ctrl_pose = PredictPoseWithLag(robot_pose, lag, meas_vx, meas_wz);

    std::size_t seg = raw_seg;
    double t = raw_t;
    double d2 = raw_d2;
    if (lag > 1e-4) {
      project_pose(ctrl_pose, raw_seg, true, seg, t, d2);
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
  return cmd;
}

}  // namespace umeonigiri_autonomy
