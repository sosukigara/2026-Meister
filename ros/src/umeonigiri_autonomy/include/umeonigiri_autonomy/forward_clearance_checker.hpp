// SPDX-License-Identifier: MIT
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

namespace umeonigiri_autonomy {

struct ForwardClearanceResult {
  bool blocked{false};
  double speed_scale{1.0};
  uint8_t max_cost{0};
  double lateral_bias_m{0.0};
};

/// Fast ROS-independent forward collision clearance checker (Track L2).
/// Applies exact circumradius-cost early pruning, precomputed footprint perimeter
/// samples, trig recurrence and resolution-adaptive simulation steps.
class ForwardClearanceChecker {
 public:
  ForwardClearanceChecker() = default;

  /// Costmap-derived parameters. Call again when footprint/resolution changes.
  void Configure(double resolution, double inflation_radius, double cost_scaling_factor);
  void SetFootprint(const std::vector<Point2D>& footprint);

  /// Evaluate under the caller-held costmap mutex.
  /// cell_checks (optional) counts inspected costmap cells for load tests.
  ForwardClearanceResult Evaluate(const uint8_t* char_map, int size_x, int size_y,
                                  double origin_x, double origin_y, double x, double y,
                                  double yaw, double vx, double wz, double check_time_s,
                                  std::size_t* cell_checks = nullptr) const;

  double circumradius() const { return circumradius_; }
  double inscribed_radius() const { return inscribed_radius_; }
  double safe_center_cost_threshold() const { return safe_center_cost_threshold_; }
  bool pruning_available() const { return prune_enabled_; }
  std::size_t perimeter_sample_count() const { return perimeter_.size(); }

 private:
  struct Sample {
    float x{0.0f};
    float y{0.0f};
  };

  void UpdateDerived();
  void RebuildPerimeter();

  double resolution_{0.025};
  double inflation_radius_{0.55};
  double cost_scaling_factor_{8.0};
  double circumradius_{0.0};
  double inscribed_radius_{0.0};
  double safe_center_cost_threshold_{0.0};
  bool prune_enabled_{false};
  std::vector<Point2D> footprint_;
  std::vector<Sample> perimeter_;
};

}  // namespace umeonigiri_autonomy
