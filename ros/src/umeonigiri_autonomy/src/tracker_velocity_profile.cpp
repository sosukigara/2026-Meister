// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "exact_path_tracker_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace umeonigiri_autonomy {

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
  steer_aligning_ = false;
  steer_align_timer_s_ = 0.0;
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

  // Exact non-uniform Menger curvature handles 10:1 spacing transitions (e.g. 50 mm
  // straights into 5 mm G2 fillets) without uniform-grid stencil distortion.
  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double ax = samples_[i - 1].dx, ay = samples_[i - 1].dy;
    const double bx = samples_[i].dx, by = samples_[i].dy;
    const double cx = ax + bx, cy = ay + by;
    const double denom =
        samples_[i - 1].seg_len * samples_[i].seg_len * std::sqrt(cx * cx + cy * cy);
    if (denom > 1e-9) {
      samples_[i].curvature = std::clamp(2.0 * (ax * by - ay * bx) / denom, -8.0, 8.0);
    }
  }
  if (n >= 3) {
    samples_.front().curvature = samples_[1].curvature;
    samples_.back().curvature = samples_[n - 2].curvature;
  }
  // Zero-phase [0.25, 0.5, 0.25] binomial smoothing removes polyline quantization noise.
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
  // Arc-length central-difference dk/ds with zero-phase smoothing for noise-free O(1) lookup.
  if (n >= 3) {
    for (std::size_t i = 1; i + 1 < n; ++i) {
      const double ds = samples_[i + 1].s - samples_[i - 1].s;
      if (ds > 1e-6) {
        samples_[i].dk_ds =
            std::clamp((samples_[i + 1].curvature - samples_[i - 1].curvature) / ds, -40.0, 40.0);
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
      const double half_l = 0.5 * cfg_.wheelbase_m;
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

}  // namespace umeonigiri_autonomy
