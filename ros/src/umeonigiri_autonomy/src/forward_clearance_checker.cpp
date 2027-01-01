// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/forward_clearance_checker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace umeonigiri_autonomy {
namespace {

constexpr uint8_t kNoInformation = 255;
constexpr uint8_t kInscribedInflated = 253;
constexpr uint8_t kLethalObstacle = 254;
constexpr uint8_t kSlowdownCostThreshold = 180;
constexpr double kHalfCellDiagonalFactor = 0.7071067811865476;

double DistancePointToSegment(double px, double py, const Point2D& a, const Point2D& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double l2 = dx * dx + dy * dy;
  if (l2 <= 1e-18) {
    return std::hypot(px - a.x, py - a.y);
  }
  const double t = std::clamp(((px - a.x) * dx + (py - a.y) * dy) / l2, 0.0, 1.0);
  return std::hypot(px - (a.x + t * dx), py - (a.y + t * dy));
}

}  // namespace

void ForwardClearanceChecker::Configure(double resolution, double inflation_radius,
                                        double cost_scaling_factor) {
  resolution_ = (std::isfinite(resolution) && resolution > 1e-9)
                    ? resolution
                    : 0.025;
  inflation_radius_ = (std::isfinite(inflation_radius) && inflation_radius >= 0.0)
                          ? inflation_radius
                          : 0.0;
  cost_scaling_factor_ = (std::isfinite(cost_scaling_factor) && cost_scaling_factor > 0.0)
                             ? cost_scaling_factor
                             : 0.0;
  // Re-sample the cached perimeter when the grid resolution changes.
  if (!footprint_.empty()) {
    RebuildPerimeter();
  }
  UpdateDerived();
}

void ForwardClearanceChecker::SetFootprint(const std::vector<Point2D>& footprint) {
  if (footprint.size() == footprint_.size()) {
    bool same = true;
    for (std::size_t i = 0; i < footprint.size(); ++i) {
      if (footprint[i].x != footprint_[i].x || footprint[i].y != footprint_[i].y) {
        same = false;
        break;
      }
    }
    if (same) return;
  }
  footprint_ = footprint;
  RebuildPerimeter();
  UpdateDerived();
}

void ForwardClearanceChecker::RebuildPerimeter() {
  perimeter_.clear();
  if (footprint_.size() < 2) {
    circumradius_ = 0.0;
    inscribed_radius_ = 0.0;
    return;
  }
  double max_r = 0.0;
  double min_edge_dist = std::numeric_limits<double>::infinity();
  const std::size_t n = footprint_.size();
  for (std::size_t i = 0; i < n; ++i) {
    const Point2D& pt = footprint_[i];
    const Point2D& next = footprint_[(i + 1) % n];
    max_r = std::max(max_r, std::hypot(pt.x, pt.y));
    min_edge_dist = std::min(min_edge_dist, DistancePointToSegment(0.0, 0.0, pt, next));
    const double edge_len = std::hypot(next.x - pt.x, next.y - pt.y);
    const int edge_steps = std::max(1, static_cast<int>(std::ceil(edge_len / resolution_)));
    for (int k = 0; k < edge_steps; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(edge_steps);
      perimeter_.push_back({static_cast<float>(pt.x + t * (next.x - pt.x)),
                            static_cast<float>(pt.y + t * (next.y - pt.y))});
    }
  }
  circumradius_ = max_r;
  inscribed_radius_ = std::isfinite(min_edge_dist) ? min_edge_dist : 0.0;
}

void ForwardClearanceChecker::UpdateDerived() {
  // Safe pruning requires the inflation radius to cover the circumradius plus one
  // cell of discretization margin, otherwise never skip the footprint perimeter.
  const bool geometry_valid = circumradius_ > 1e-6 && cost_scaling_factor_ > 1e-6 &&
                              inflation_radius_ > circumradius_ + 1.4142135623730951 * resolution_;
  prune_enabled_ = geometry_valid;
  if (!geometry_valid) {
    safe_center_cost_threshold_ = 0.0;
    return;
  }
  // A cell with cost c < c_safe is farther than circumradius + half cell diagonal
  // from every lethal cell center (Nav2 InflationLayer cost decay:
  // c(d) = floor(252 * exp(-k_scale * (d - r_in)))).
  const double d_safe = circumradius_ + 1.4142135623730951 * resolution_;
  const double c_safe =
      252.0 * std::exp(-cost_scaling_factor_ * std::max(0.0, d_safe - inscribed_radius_));
  safe_center_cost_threshold_ = std::max(0.0, std::floor(c_safe) - 2.0);
}

ForwardClearanceResult ForwardClearanceChecker::Evaluate(
    const uint8_t* char_map, int size_x, int size_y, double origin_x, double origin_y,
    double x, double y, double yaw, double vx, double wz, double check_time_s,
    std::size_t* cell_checks) const {
  ForwardClearanceResult res;
  if (!char_map || size_x <= 0 || size_y <= 0 || !std::isfinite(resolution_) ||
      resolution_ <= 1e-9 || !std::isfinite(origin_x) || !std::isfinite(origin_y) ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(vx) || !std::isfinite(wz) || check_time_s <= 0.02) {
    return res;
  }
  const double inv_res = 1.0 / resolution_;
  auto world_to_cell = [&](double wx, double wy, std::size_t& mx_out,
                           std::size_t& my_out) -> bool {
    const double fx = std::floor((wx - origin_x) * inv_res);
    const double fy = std::floor((wy - origin_y) * inv_res);
    if (fx < 0.0 || fy < 0.0 || fx >= static_cast<double>(size_x) ||
        fy >= static_cast<double>(size_y)) {
      return false;
    }
    mx_out = static_cast<std::size_t>(fx);
    my_out = static_cast<std::size_t>(fy);
    return true;
  };
  const std::size_t stride_x = static_cast<std::size_t>(size_x);
  const double start_x = x;
  const double start_y = y;
  uint8_t c0 = 0;
  bool start_in_collision = false;
  bool start_checked = false;

  // Resolution-adaptive step: bound the combined translation + rotation sweep of
  // any footprint point to half a cell per sample so no cell can be skipped.
  double step_dt = check_time_s;
  const double sweep_rate =
      std::fabs(vx) + std::fabs(wz) * std::max(circumradius_, resolution_);
  if (sweep_rate > 1e-6) {
    step_dt = std::min(step_dt, 0.5 * resolution_ / sweep_rate);
  }
  // Never coarser than the baseline e52b468 0.05 s sampling.
  step_dt = std::min(step_dt, 0.05);
  if (!std::isfinite(step_dt) || step_dt <= 1e-4) {
    step_dt = check_time_s;
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(check_time_s / step_dt)));
  const double dt = check_time_s / static_cast<double>(steps);
  const double dyaw = wz * dt;
  const double ds = vx * dt;
  const double cos_d = std::cos(dyaw);
  const double sin_d = std::sin(dyaw);
  double cos_mid = std::cos(yaw + 0.5 * dyaw);
  double sin_mid = std::sin(yaw + 0.5 * dyaw);
  double cos_yaw = std::cos(yaw);
  double sin_yaw = std::sin(yaw);
  uint8_t max_cost = 0;
  const double prune_threshold = safe_center_cost_threshold_;
  for (int i = 1; i <= steps; ++i) {
    x += ds * cos_mid;
    y += ds * sin_mid;
    const double next_cos = cos_mid * cos_d - sin_mid * sin_d;
    const double next_sin = sin_mid * cos_d + cos_mid * sin_d;
    cos_mid = next_cos;
    sin_mid = next_sin;
    const double next_cos_yaw = cos_yaw * cos_d - sin_yaw * sin_d;
    const double next_sin_yaw = sin_yaw * cos_d + cos_yaw * sin_d;
    cos_yaw = next_cos_yaw;
    sin_yaw = next_sin_yaw;
    std::size_t mx = 0;
    std::size_t my = 0;
    if (!world_to_cell(x, y, mx, my)) {
      break;
    }
    if (cell_checks) ++(*cell_checks);
    const uint8_t c = char_map[my * stride_x + mx];
    if (c != kNoInformation) {
      if (c >= kInscribedInflated) {
        if (!start_checked) {
          start_checked = true;
          std::size_t mx0 = 0;
          std::size_t my0 = 0;
          if (world_to_cell(start_x, start_y, mx0, my0)) {
            if (cell_checks) ++(*cell_checks);
            c0 = char_map[my0 * stride_x + mx0];
            start_in_collision = (c0 != kNoInformation) && (c0 >= kInscribedInflated);
          }
        }
        if (!(start_in_collision && i <= 2 && c < c0)) {
          res.blocked = true;
          res.speed_scale = 0.0;
          res.max_cost = c;
          return res;
        }
      } else if (c > max_cost) {
        max_cost = c;
      }
    }
    // Exact circumradius-cost pruning: if the center cell cost is below the
    // guaranteed-safe threshold, no footprint point can touch a lethal obstacle.
    if (prune_enabled_ && c != kNoInformation && static_cast<double>(c) < prune_threshold) {
      continue;
    }
    if (!perimeter_.empty()) {
      for (const Sample& s : perimeter_) {
        const double fx = x + static_cast<double>(s.x) * cos_yaw -
                          static_cast<double>(s.y) * sin_yaw;
        const double fy = y + static_cast<double>(s.x) * sin_yaw +
                          static_cast<double>(s.y) * cos_yaw;
        std::size_t fmx = 0;
        std::size_t fmy = 0;
        if (world_to_cell(fx, fy, fmx, fmy)) {
          if (cell_checks) ++(*cell_checks);
          const uint8_t fc = char_map[fmy * stride_x + fmx];
          if (fc != kNoInformation && fc >= kLethalObstacle) {
            res.blocked = true;
            res.speed_scale = 0.0;
            return res;
          }
        }
      }
    }
  }
  res.max_cost = max_cost;
  if (max_cost >= kSlowdownCostThreshold) {
    const double frac = static_cast<double>(max_cost - kSlowdownCostThreshold) /
                        static_cast<double>(kInscribedInflated - kSlowdownCostThreshold);
    res.speed_scale = std::clamp(1.0 - 0.5 * frac, 0.5, 1.0);
  }
  auto sample_cost = [&](double wx, double wy) -> double {
    std::size_t mx = 0, my = 0;
    if (!world_to_cell(wx, wy, mx, my)) return 0.0;
    const uint8_t c = char_map[my * stride_x + mx];
    if (c == kNoInformation) return 0.0;
    return static_cast<double>(std::min<uint8_t>(c, 252));
  };
  const double look = 0.30, side = 0.24;
  const double ax = start_x + look * std::cos(yaw);
  const double ay = start_y + look * std::sin(yaw);
  const double cl = sample_cost(ax - side * std::sin(yaw), ay + side * std::cos(yaw));
  const double cr = sample_cost(ax + side * std::sin(yaw), ay - side * std::cos(yaw));
  res.lateral_bias_m = std::clamp(0.15 * (cr - cl) / 140.0, -0.15, 0.15);
  return res;
}

}  // namespace umeonigiri_autonomy
