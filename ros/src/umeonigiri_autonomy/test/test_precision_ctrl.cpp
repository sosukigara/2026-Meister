// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"

namespace umeonigiri_autonomy {
namespace {

std::vector<Point2D> ArcPath(double radius_m, double angle_rad) {
  std::vector<Point2D> path;
  const int n = 60;
  for (int i = 0; i <= n; ++i) {
    const double a = angle_rad * static_cast<double>(i) / n;
    path.push_back({radius_m * std::sin(a), radius_m * (1.0 - std::cos(a))});
  }
  return path;
}

TEST(PrecisionCtrlTest, BidirectionalTerminalReversesOnSmallOvershoot) {
  TrackerConfig cfg;
  cfg.enable_bidirectional_terminal = true;
  cfg.terminal_max_reverse_m = 0.15;
  cfg.goal_xy_tolerance = 0.002;
  cfg.goal_yaw_tolerance = 0.01;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath({{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}}, 0.0);
  Pose2D pose{1.010, 0.0, 0.0};
  for (int i = 0; i < 5; ++i) {
    const TrackerCommand cmd = tracker.ComputeVelocity(pose, 0.02, 0.0, 0.0);
    EXPECT_FALSE(cmd.rotating_to_goal);
    if (i > 0) {
      EXPECT_LT(cmd.vx, -0.005) << "must micro-reverse rather than 180deg pivot";
    }
    pose.x += cmd.vx * 0.02;
  }
}

TEST(PrecisionCtrlTest, SteerAlignGateHoldsVxZeroThenTimesOut) {
  TrackerConfig cfg;
  cfg.wheelbase_m = 0.6075;
  cfg.max_steer_rate_rad_s = 2.2;
  cfg.steer_align_tolerance_rad = 0.10;
  cfg.steer_align_timeout_s = 0.6;
  cfg.min_turning_radius_m = 0.0;
  cfg.goal_xy_tolerance = 0.02;
  ExactPathTrackerCore tracker(cfg);
  const auto path = ArcPath(0.90, 0.8);
  tracker.SetPath(path, std::atan2(path[1].y - path[0].y, path[1].x - path[0].x));
  Pose2D pose{path[0].x, path[0].y, std::atan2(path[1].y - path[0].y, path[1].x - path[0].x)};
  tracker.SetSteerAngleMeasurementRad(0.0);
  const TrackerCommand first = tracker.ComputeVelocity(pose, 0.02, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(first.vx, 0.0);
  EXPECT_GT(std::fabs(first.wz), 0.01);
  bool released = false;
  for (int i = 0; i < 60; ++i) {
    tracker.SetSteerAngleMeasurementRad(0.0);
    const TrackerCommand cmd = tracker.ComputeVelocity(pose, 0.02, 0.0, 0.0);
    if (cmd.vx > 0.01) {
      released = true;
      break;
    }
  }
  EXPECT_TRUE(released);
}

}  // namespace
}  // namespace umeonigiri_autonomy
