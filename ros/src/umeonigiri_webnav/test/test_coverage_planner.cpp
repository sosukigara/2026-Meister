// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "umeonigiri_webnav/coverage_planner.hpp"

namespace umeonigiri_webnav {
namespace {

nav_msgs::msg::OccupancyGrid MakeRoom(int w, int h, double res) {
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = static_cast<uint32_t>(w);
  grid.info.height = static_cast<uint32_t>(h);
  grid.info.resolution = static_cast<float>(res);
  grid.info.origin.position.x = -2.0;
  grid.info.origin.position.y = -2.0;
  grid.data.assign(static_cast<std::size_t>(w) * h, 0);
  // 1-cell border walls
  for (int c = 0; c < w; ++c) {
    grid.data[static_cast<std::size_t>(c)] = 100;
    grid.data[static_cast<std::size_t>(h - 1) * w + c] = 100;
  }
  for (int r = 0; r < h; ++r) {
    grid.data[static_cast<std::size_t>(r) * w] = 100;
    grid.data[static_cast<std::size_t>(r) * w + (w - 1)] = 100;
  }
  return grid;
}

TEST(CoveragePlanner, SweepsEntireFreeRoomWithWallClearance) {
  // 4.0m x 4.0m room at 0.05 m/cell (80x80)
  const auto grid = MakeRoom(80, 80, 0.05);
  const auto wps = PlanFloorCoverage(grid, 0.48, 0.40);
  ASSERT_GE(wps.size(), 10u);

  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  int turnaround_stops = 0;
  for (std::size_t i = 0; i < wps.size(); ++i) {
    const auto& wp = wps[i];
    // Must stay at least ~0.35m inside [-2.0, +2.0] walls
    EXPECT_GE(wp.x, -1.65);
    EXPECT_LE(wp.x, 1.65);
    EXPECT_GE(wp.y, -1.65);
    EXPECT_LE(wp.y, 1.65);
    if (wp.stop) {
      ++turnaround_stops;
      // Turnaround stop must occur only before a lane heading reversal (never on the final point).
      ASSERT_LT(i + 1, wps.size());
      EXPECT_GT(std::abs(std::remainder(wps[i + 1].yaw - wp.yaw, 2.0 * M_PI)), 1.5);
    }
    min_x = std::min(min_x, wp.x);
    max_x = std::max(max_x, wp.x);
    min_y = std::min(min_y, wp.y);
    max_y = std::max(max_y, wp.y);
  }
  EXPECT_GT(turnaround_stops, 0);
  EXPECT_FALSE(wps.back().stop);
  // Must span most of the navigable 3.2m x 3.2m interior
  EXPECT_GT(max_x - min_x, 2.8);
  EXPECT_GT(max_y - min_y, 2.8);
}

TEST(CoveragePlanner, ReturnsEmptyForNonFiniteInputs) {
  const auto grid = MakeRoom(40, 40, 0.05);
  EXPECT_TRUE(PlanFloorCoverage(grid, std::numeric_limits<double>::quiet_NaN(), 0.30).empty());
  EXPECT_TRUE(PlanFloorCoverage(grid, 0.48, std::numeric_limits<double>::infinity()).empty());
  auto bad_grid = grid;
  bad_grid.info.resolution = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(PlanFloorCoverage(bad_grid, 0.48, 0.30).empty());
}

TEST(CoveragePlanner, ReturnsEmptyForAllUnknownMap) {
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 20;
  grid.info.height = 20;
  grid.info.resolution = 0.05f;
  grid.data.assign(400, -1);
  EXPECT_TRUE(PlanFloorCoverage(grid).empty());
}

TEST(CoveragePlanner, AlignsSweepToTiltedCorridorViaPca) {
  // 8m x 8m grid containing a 5m x 1.8m corridor tilted at +45 deg.
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 160;
  grid.info.height = 160;
  grid.info.resolution = 0.05f;
  grid.info.origin.position.x = -4.0;
  grid.info.origin.position.y = -4.0;
  grid.data.assign(160u * 160u, 100);
  const double c45 = std::cos(M_PI / 4.0);
  const double s45 = std::sin(M_PI / 4.0);
  for (int r = 0; r < 160; ++r) {
    const double y = -4.0 + (r + 0.5) * 0.05;
    for (int c = 0; c < 160; ++c) {
      const double x = -4.0 + (c + 0.5) * 0.05;
      const double u = x * c45 + y * s45;
      const double v = -x * s45 + y * c45;
      if (std::abs(u) <= 2.5 && std::abs(v) <= 0.9) {
        grid.data[static_cast<std::size_t>(r) * 160u + c] = 0;
      }
    }
  }
  const auto wps = PlanFloorCoverage(grid, 0.45, 0.30);
  ASSERT_GE(wps.size(), 4u);
  int turnarounds = 0;
  for (std::size_t i = 0; i < wps.size(); ++i) {
    // Lane yaw must align with +45 deg or -135 deg (within 10 deg).
    const double d_fwd = std::abs(std::remainder(wps[i].yaw - M_PI / 4.0, 2.0 * M_PI));
    const double d_rev = std::abs(std::remainder(wps[i].yaw + 3.0 * M_PI / 4.0, 2.0 * M_PI));
    EXPECT_LT(std::min(d_fwd, d_rev), 0.18);
    if (wps[i].stop) ++turnarounds;
  }
  // Along the 1.2m usable width at 0.45m spacing, <= 4 turnarounds vs ~10+ axis-aligned.
  EXPECT_LE(turnarounds, 4);
}

TEST(CoveragePlanner, DecomposesObstacleSplitRoomWithoutRowJumping) {
  // 5.0m x 4.0m room with a central vertical divider leaving top/bottom gaps.
  auto grid = MakeRoom(100, 80, 0.05);
  for (int r = 15; r < 65; ++r) {
    for (int c = 48; c <= 51; ++c) {
      grid.data[static_cast<std::size_t>(r) * 100u + c] = 100;
    }
  }
  const auto wps = PlanFloorCoverage(grid, 0.48, 0.30, std::make_pair(-1.5, -1.5));
  ASSERT_GE(wps.size(), 12u);

  // Count how many times consecutive waypoints cross the central divider x = 0.5 (col 50 -> -2 + 2.5 = 0.5).
  int divider_crossings = 0;
  for (std::size_t i = 0; i + 1 < wps.size(); ++i) {
    const double a = wps[i].x - 0.5;
    const double b = wps[i + 1].x - 0.5;
    if ((a < -0.15 && b > 0.15) || (a > 0.15 && b < -0.15)) {
      ++divider_crossings;
    }
  }
  // Cell decomposition finishes one side before crossing, instead of crossing every row (~6+ times).
  EXPECT_LE(divider_crossings, 3);
}

}  // namespace
}  // namespace umeonigiri_webnav
