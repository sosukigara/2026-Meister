// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_COVERAGE_PLANNER_HPP_
#define UMEONIGIRI_WEBNAV_COVERAGE_PLANNER_HPP_

#include <optional>
#include <utility>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

inline constexpr double kMinCoverageSpacingM = 0.20;
inline constexpr double kMaxCoverageSpacingM = 2.0;
inline constexpr double kMinCoverageClearanceM = 0.10;
inline constexpr double kMaxCoverageClearanceM = 1.5;

// Generates a boustrophedon (lawnmower) floor-coverage waypoint sequence across all
// navigable free space in the OccupancyGrid so the eye-in-hand camera sweeps every
// reachable floor cell at least once.
std::vector<Waypoint> PlanFloorCoverage(
    const nav_msgs::msg::OccupancyGrid& grid,
    double spacing_m = 0.48,
    double clearance_m = 0.30,
    std::optional<std::pair<double, double>> start_xy = std::nullopt);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_COVERAGE_PLANNER_HPP_
