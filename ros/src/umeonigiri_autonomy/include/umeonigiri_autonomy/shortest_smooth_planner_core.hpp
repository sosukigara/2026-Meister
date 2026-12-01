// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>
#include <functional>
#include <vector>

namespace umeonigiri_autonomy {

struct Point2D {
  double x{0.0};
  double y{0.0};
};

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct CostGridView {
  const uint8_t* data{nullptr};
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
};

struct PlannerConfig {
  // Cost >= obstacle_cost is treated as impassable (Nav2 INSCRIBED = 253, LETHAL = 254).
  uint8_t obstacle_cost{253};
  // Line-of-sight and smoothing avoid cells >= safety_cost to keep clearance from walls.
  uint8_t safety_cost{180};
  bool allow_unknown{true};
  // Soft penalty weight for inflated cells during A*/JPS (small to keep near-shortest paths).
  double cost_weight{0.35};
  // Snap radius [m] if start/goal falls slightly inside an inflated obstacle cell.
  double goal_tolerance_m{0.25};
  // Output point spacing [m].
  double sample_spacing_m{0.05};
  // Optional minimum turning radius [m] to scale G2 fillet setback for real-robot kinematics.
  double min_turning_radius_m{0.0};
  // Smoothing parameters (>0 enables analytical G2 quintic Bezier corner fillets).
  int smooth_iterations{160};
  double smooth_weight{0.45};
  double data_weight{0.015};
  int max_expansions{250000};
};

struct PlanResult {
  bool success{false};
  std::vector<Pose2D> poses;
  double path_length_m{0.0};
  double max_curvature_inv_m{0.0};
};

// Pure C++17 shortest-and-smooth path planner (ROS-independent):
// 1) Cost-accumulating SWAR Jump Point Search
// 2) Supercover line-of-sight string pulling + endpoint hook pruning
// 3) Collision-guarded G2 quintic Bezier corner filleting + fixed-spacing resampling
PlanResult PlanShortestSmoothPath(
    const CostGridView& grid,
    const Point2D& start,
    const Point2D& goal,
    const PlannerConfig& cfg = PlannerConfig{},
    const std::function<bool()>& cancel_checker = {});

}  // namespace umeonigiri_autonomy
