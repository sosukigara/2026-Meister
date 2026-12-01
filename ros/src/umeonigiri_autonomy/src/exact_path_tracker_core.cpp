// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace umeonigiri_autonomy {
namespace {

constexpr double kPi = 3.14159265358979323846;

inline double WrapAngle(double a) {
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

inline double Sinc(double x) {
  if (std::abs(x) < 1e-4) {
    return 1.0 - (x * x) / 6.0;
  }
  return std::sin(x) / x;
}

}  // namespace

ExactPathTrackerCore::ExactPathTrackerCore(const TrackerConfig& cfg) : cfg_(cfg) {}

void ExactPathTrackerCore::SetConfig(const TrackerConfig& cfg) { cfg_ = cfg; }

void ExactPathTrackerCore::Reset() {
  last_seg_idx_ = 0;
  rotating_to_start_ = false;
  prev_vx_ = 0.0;
  prev_wz_ = 0.0;
}

void ExactPathTrackerCore::SetPath(const std::vector<Point2D>& path) {
  samples_.clear();
  last_seg_idx_ = 0;
  rotating_to_start_ = false;
  if (path.size() < 2) {
    return;
  }

  // Deduplicate near-identical consecutive points to avoid zero-length segments.
  std::vector<Point2D> pts;
  pts.reserve(path.size());
  pts.push_back(path.front());
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (std::hypot(path[i].x - pts.back().x, path[i].y - pts.back().y) > 1e-4) {
      pts.push_back(path[i]);
    }
  }
  if (pts.size() < 2) {
    return;
  }

  const std::size_t n = pts.size();
  samples_.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    samples_[i].x = pts[i].x;
    samples_[i].y = pts[i].y;
    if (i > 0) {
      samples_[i].s = samples_[i - 1].s +
                      std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
  }

  // Tangent yaw via central differences.
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t i0 = (i == 0) ? 0 : i - 1;
    const std::size_t i1 = (i + 1 < n) ? i + 1 : n - 1;
    samples_[i].yaw = std::atan2(pts[i1].y - pts[i0].y, pts[i1].x - pts[i0].x);
  }

  // Signed Menger curvature at interior points, then 3-tap smoothing to suppress grid noise.
  std::vector<double> raw_k(n, 0.0);
  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double ax = pts[i].x - pts[i - 1].x;
    const double ay = pts[i].y - pts[i - 1].y;
    const double bx = pts[i + 1].x - pts[i].x;
    const double by = pts[i + 1].y - pts[i].y;
    const double cx = pts[i + 1].x - pts[i - 1].x;
    const double cy = pts[i + 1].y - pts[i - 1].y;
    const double denom = std::hypot(ax, ay) * std::hypot(bx, by) * std::hypot(cx, cy);
    if (denom > 1e-9) {
      const double signed_cross2 = 2.0 * (ax * by - ay * bx);
      raw_k[i] = std::clamp(signed_cross2 / denom, -8.0, 8.0);
    }
  }
  if (n >= 3) {
    raw_k.front() = raw_k[1];
    raw_k.back() = raw_k[n - 2];
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (i == 0 || i + 1 == n) {
      samples_[i].curvature = raw_k[i];
    } else {
      samples_[i].curvature = 0.25 * raw_k[i - 1] + 0.5 * raw_k[i] + 0.25 * raw_k[i + 1];
    }
  }

  // Curvature-limited velocity profile (forward + backward pass for non-stop cornering).
  for (std::size_t i = 0; i < n; ++i) {
    const double ak = std::abs(samples_[i].curvature);
    double v_cap = cfg_.max_linear_vel;
    if (ak > 1e-4) {
      v_cap = std::min(v_cap, std::sqrt(cfg_.max_lateral_accel / ak));
      v_cap = std::min(v_cap, (0.85 * cfg_.max_angular_vel) / ak);
    }
    samples_[i].v_ref = std::max(cfg_.min_linear_vel, v_cap);
  }
  samples_.back().v_ref = 0.0;

  // Backward deceleration pass so the robot slows down smoothly BEFORE entering corners or goal.
  for (std::size_t i = n - 1; i > 0; --i) {
    const double ds = samples_[i].s - samples_[i - 1].s;
    const double v_next = samples_[i].v_ref;
    const double v_allow = std::sqrt(v_next * v_next + 2.0 * cfg_.max_linear_decel * ds);
    samples_[i - 1].v_ref = std::min(samples_[i - 1].v_ref, v_allow);
  }

  // Forward acceleration pass from current velocity.
  const double v0 = std::max(cfg_.min_linear_vel, std::min(prev_vx_, samples_.front().v_ref));
  samples_.front().v_ref = std::min(samples_.front().v_ref, std::max(v0, cfg_.min_linear_vel));
  for (std::size_t i = 1; i < n; ++i) {
    const double ds = samples_[i].s - samples_[i - 1].s;
    const double v_prev = samples_[i - 1].v_ref;
    const double v_allow = std::sqrt(v_prev * v_prev + 2.0 * cfg_.max_linear_accel * ds);
    samples_[i].v_ref = std::min(samples_[i].v_ref, v_allow);
  }
}

double ExactPathTrackerCore::SampleCurvatureAtArc(double s_query) const {
  if (samples_.empty()) {
    return 0.0;
  }
  if (s_query <= samples_.front().s) {
    return samples_.front().curvature;
  }
  if (s_query >= samples_.back().s) {
    return samples_.back().curvature;
  }
  auto it = std::lower_bound(
      samples_.begin(), samples_.end(), s_query,
      [](const PathSample& a, double s) { return a.s < s; });
  if (it == samples_.begin()) {
    return it->curvature;
  }
  const auto& p1 = *it;
  const auto& p0 = *(it - 1);
  const double ds = p1.s - p0.s;
  const double t = (ds > 1e-9) ? std::clamp((s_query - p0.s) / ds, 0.0, 1.0) : 0.0;
  return p0.curvature + t * (p1.curvature - p0.curvature);
}

TrackerCommand ExactPathTrackerCore::ComputeVelocity(const Pose2D& robot_pose, double dt_s) {
  TrackerCommand cmd;
  if (samples_.size() < 2) {
    prev_vx_ = 0.0;
    prev_wz_ = 0.0;
    return cmd;
  }
  const double dt = std::clamp(dt_s, 0.005, 0.2);

  // Local window closest-segment search; falls back to full scan if far from path.
  auto search_range = [&](std::size_t lo, std::size_t hi,
                          std::size_t& best_seg, double& best_t, double& best_d2) {
    best_d2 = std::numeric_limits<double>::infinity();
    best_seg = lo;
    best_t = 0.0;
    for (std::size_t i = lo; i < hi; ++i) {
      const double ax = samples_[i].x;
      const double ay = samples_[i].y;
      const double dx = samples_[i + 1].x - ax;
      const double dy = samples_[i + 1].y - ay;
      const double l2 = dx * dx + dy * dy;
      double t = 0.0;
      if (l2 > 1e-12) {
        t = std::clamp(((robot_pose.x - ax) * dx + (robot_pose.y - ay) * dy) / l2, 0.0, 1.0);
      }
      const double px = ax + t * dx;
      const double py = ay + t * dy;
      const double d2 = (robot_pose.x - px) * (robot_pose.x - px) +
                        (robot_pose.y - py) * (robot_pose.y - py);
      if (d2 < best_d2) {
        best_d2 = d2;
        best_seg = i;
        best_t = t;
      }
    }
  };

  const std::size_t max_seg = samples_.size() - 1;
  const std::size_t win_lo = (last_seg_idx_ > 5) ? (last_seg_idx_ - 5) : 0;
  const std::size_t win_hi = std::min(max_seg, last_seg_idx_ + 45);

  std::size_t seg = 0;
  double t = 0.0;
  double d2 = 0.0;
  search_range(win_lo, win_hi, seg, t, d2);
  if (d2 > 0.25 * 0.25) {
    search_range(0, max_seg, seg, t, d2);
  }
  last_seg_idx_ = seg;

  const PathSample& p0 = samples_[seg];
  const PathSample& p1 = samples_[seg + 1];
  const double ref_x = p0.x + t * (p1.x - p0.x);
  const double ref_y = p0.y + t * (p1.y - p0.y);
  const double ref_s = p0.s + t * (p1.s - p0.s);
  const double ref_yaw = WrapAngle(p0.yaw + t * WrapAngle(p1.yaw - p0.yaw));
  const double ref_v = p0.v_ref + t * (p1.v_ref - p0.v_ref);
  const double rem_dist = std::max(0.0, samples_.back().s - ref_s);
  const double goal_dist = std::hypot(samples_.back().x - robot_pose.x,
                                      samples_.back().y - robot_pose.y);

  cmd.remaining_dist_m = rem_dist;

  // Goal reached check (stopping accuracy is secondary; stop cleanly within tolerance).
  if (goal_dist <= cfg_.goal_xy_tolerance && rem_dist <= cfg_.goal_xy_tolerance * 2.0) {
    cmd.goal_reached = true;
    cmd.vx = 0.0;
    cmd.wz = 0.0;
    prev_vx_ = 0.0;
    prev_wz_ = 0.0;
    return cmd;
  }

  // Transform path error into robot body frame.
  const double dx = ref_x - robot_pose.x;
  const double dy = ref_y - robot_pose.y;
  const double c = std::cos(robot_pose.yaw);
  const double s = std::sin(robot_pose.yaw);
  const double e_y = -dx * s + dy * c;
  const double e_theta = WrapAngle(ref_yaw - robot_pose.yaw);

  cmd.cross_track_error_m = e_y;
  cmd.heading_error_rad = e_theta;

  // Rotate in place ONLY when facing away from the path (typically at mission start).
  if (!rotating_to_start_ && std::abs(e_theta) > cfg_.start_rotate_enter_rad) {
    rotating_to_start_ = true;
  } else if (rotating_to_start_ && std::abs(e_theta) < cfg_.start_rotate_exit_rad) {
    rotating_to_start_ = false;
  }

  double target_vx = 0.0;
  double target_wz = 0.0;

  if (rotating_to_start_) {
    cmd.rotating_to_start = true;
    target_vx = 0.0;
    target_wz = std::clamp(2.2 * e_theta, -cfg_.start_rotate_vel, cfg_.start_rotate_vel);
  } else {
    // Non-stop Kanayama tracking law: curvature FF + lateral & heading error FB.
    const double k_ff = SampleCurvatureAtArc(ref_s + cfg_.curvature_lookahead_m);
    const double cos_scale = std::max(0.25, std::cos(e_theta));
    target_vx = ref_v * cos_scale;
    if (rem_dist > cfg_.goal_xy_tolerance) {
      target_vx = std::max(target_vx, cfg_.min_linear_vel);
    }
    target_vx = std::clamp(target_vx, 0.0, cfg_.max_linear_vel);

    target_wz = target_vx * k_ff +
                cfg_.k_y * target_vx * Sinc(e_theta) * e_y +
                cfg_.k_theta * e_theta;

    // Curvature-preserving saturation: if wz saturates, scale vx proportionally so
    // the robot never swings wide on tight corners.
    if (std::abs(target_wz) > cfg_.max_angular_vel) {
      const double scale = cfg_.max_angular_vel / std::abs(target_wz);
      target_wz = std::copysign(cfg_.max_angular_vel, target_wz);
      target_vx *= scale;
    }
  }

  // Smooth acceleration limiting while keeping responsiveness tight.
  const double max_dv_up = cfg_.max_linear_accel * dt;
  const double max_dv_dn = cfg_.max_linear_decel * dt;
  const double max_dw = cfg_.max_angular_accel * dt;

  const double vx_cmd = std::clamp(target_vx, prev_vx_ - max_dv_dn, prev_vx_ + max_dv_up);
  const double wz_cmd = std::clamp(target_wz, prev_wz_ - max_dw, prev_wz_ + max_dw);

  prev_vx_ = vx_cmd;
  prev_wz_ = wz_cmd;
  cmd.vx = vx_cmd;
  cmd.wz = wz_cmd;
  return cmd;
}

}  // namespace umeonigiri_autonomy
