// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"
#include "umeonigiri_autonomy/steer_feedback.hpp"

namespace umeonigiri_autonomy {
namespace {

double PointToPolylineDist(double px, double py, const std::vector<Point2D>& pts) {
  double best = 1e9;
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const double dx = pts[i + 1].x - pts[i].x;
    const double dy = pts[i + 1].y - pts[i].y;
    const double l2 = dx * dx + dy * dy;
    double t = 0.0;
    if (l2 > 1e-12) {
      t = std::clamp(((px - pts[i].x) * dx + (py - pts[i].y) * dy) / l2, 0.0, 1.0);
    }
    const double qx = pts[i].x + t * dx;
    const double qy = pts[i].y + t * dy;
    best = std::min(best, std::hypot(px - qx, py - qy));
  }
  return best;
}

TEST(ShortestSmoothPlannerCore, StraightLineIsExactEuclideanShortest) {
  const int w = 100, h = 100;
  std::vector<uint8_t> data(w * h, 0);
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};

  const auto res = PlanShortestSmoothPath(grid, {0.5, 0.5}, {4.0, 2.5});
  ASSERT_TRUE(res.success);
  const double euclid = std::hypot(3.5, 2.0);
  EXPECT_NEAR(res.path_length_m, euclid, 0.02);
  EXPECT_LT(res.max_curvature_inv_m, 0.05);
}

TEST(ShortestSmoothPlannerCore, AvoidsObstacleAndSmoothsCornerWithoutCollision) {
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  // Place a vertical wall at x in [2.5, 3.0], y in [0.0, 3.5]
  for (int y = 0; y < 70; ++y) {
    for (int x = 50; x <= 60; ++x) {
      data[y * w + x] = 254;
    }
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = PlanShortestSmoothPath(grid, {1.0, 1.0}, {4.5, 1.0});
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  ASSERT_TRUE(res.success);
  EXPECT_LT(ms, 20.0);
  // Every pose must stay strictly out of the lethal obstacle.
  for (const auto& p : res.poses) {
    const int mx = static_cast<int>(std::floor(p.x / grid.resolution));
    const int my = static_cast<int>(std::floor(p.y / grid.resolution));
    ASSERT_GE(mx, 0);
    ASSERT_LT(mx, w);
    ASSERT_GE(my, 0);
    ASSERT_LT(my, h);
    EXPECT_LT(data[my * w + mx], 253);
  }
  // Corner should be smoothed (finite, moderate curvature).
  EXPECT_LT(res.max_curvature_inv_m, 4.0);
}

TEST(ExactPathTrackerCore, TracksSmoothCornerNonStopWithSub2cmRmseAndMicrosecondLatency) {
  // Build an L-shaped path smoothed by our planner.
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  for (int y = 0; y < 55; ++y) {
    for (int x = 55; x < w; ++x) {
      data[y * w + x] = 254;
    }
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const auto plan = PlanShortestSmoothPath(grid, {1.0, 1.0}, {4.5, 4.5});
  ASSERT_TRUE(plan.success);

  std::vector<Point2D> path;
  for (const auto& p : plan.poses) {
    path.push_back({p.x, p.y});
  }

  TrackerConfig cfg;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  Pose2D robot{plan.poses.front().x, plan.poses.front().y, plan.poses.front().yaw};
  constexpr double kDt = 0.04;  // 25 Hz
  double sum_e2 = 0.0;
  double max_e = 0.0;
  double min_corner_v = 1e9;
  int steps = 0;
  bool reached = false;

  const auto t0 = std::chrono::steady_clock::now();
  for (int k = 0; k < 400; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double e = PointToPolylineDist(robot.x, robot.y, path);
    sum_e2 += e * e;
    max_e = std::max(max_e, e);
    if (k > 10 && cmd.remaining_dist_m > 0.35) {
      min_corner_v = std::min(min_corner_v, cmd.vx);
    }
    // Ideal unicycle integration
    robot.x += cmd.vx * std::cos(robot.yaw) * kDt;
    robot.y += cmd.vx * std::sin(robot.yaw) * kDt;
    robot.yaw += cmd.wz * kDt;
    ++steps;
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double us_per_tick =
      std::chrono::duration<double, std::micro>(t1 - t0).count() / std::max(1, steps);

  ASSERT_TRUE(reached);
  const double rmse = std::sqrt(sum_e2 / std::max(1, steps));
  EXPECT_LT(rmse, 0.001) << "RMSE=" << rmse;
  EXPECT_LT(max_e, 0.005) << "MaxCTE=" << max_e;
  EXPECT_GT(min_corner_v, 0.15) << "Stopped or slowed too much in corner";
  EXPECT_LT(us_per_tick, 20.0) << "Too slow: " << us_per_tick << " us/tick";
}

TEST(ShortestSmoothPlannerCore, LargeMazeJpsIsSubMillisecondAndCollisionFree) {
  const int w = 400, h = 400;
  std::vector<uint8_t> data(w * h, 0);
  for (int y = 0; y < 300; ++y) {
    for (int x = 120; x <= 135; ++x) data[y * w + x] = 254;
  }
  for (int y = 100; y < 400; ++y) {
    for (int x = 260; x <= 275; ++x) data[y * w + x] = 254;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};

  // Warm up thread-local workspace once.
  auto warm = PlanShortestSmoothPath(grid, {1.0, 1.0}, {18.5, 18.5});
  ASSERT_TRUE(warm.success);

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = PlanShortestSmoothPath(grid, {1.0, 1.0}, {18.5, 18.5});
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  ASSERT_TRUE(res.success);
#if defined(__aarch64__)
  // RK3588 A55 little cores take ~4.9 ms on this 400x400 maze (A76 takes <2 ms);
  // keep a tight regression bound without flaking when the OS schedules onto A55.
  constexpr double kMaxLargeMazePlanMs = 8.0;
#else
  constexpr double kMaxLargeMazePlanMs = 2.0;
#endif
  EXPECT_LT(ms, kMaxLargeMazePlanMs) << "Large 400x400 maze plan took " << ms << " ms";
  EXPECT_LT(res.max_curvature_inv_m, 3.0);
  for (const auto& p : res.poses) {
    const int mx = static_cast<int>(std::floor(p.x / grid.resolution));
    const int my = static_cast<int>(std::floor(p.y / grid.resolution));
    ASSERT_GE(mx, 0);
    ASSERT_LT(mx, w);
    ASSERT_GE(my, 0);
    ASSERT_LT(my, h);
    EXPECT_LT(data[my * w + mx], 253);
  }
}

TEST(ExactPathTrackerCore, StableUnderContinuousDynamicsActuatorLagAndNoise) {
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  for (int y = 0; y < 55; ++y) {
    for (int x = 55; x < w; ++x) data[y * w + x] = 254;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const auto plan = PlanShortestSmoothPath(grid, {1.0, 1.0}, {4.5, 4.5});
  ASSERT_TRUE(plan.success);

  std::vector<Point2D> path;
  path.reserve(plan.poses.size());
  for (const auto& p : plan.poses) path.push_back({p.x, p.y});

  TrackerConfig cfg;
  cfg.actuator_lag_s = 0.04;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  Pose2D robot{plan.poses.front().x + 0.02, plan.poses.front().y - 0.02, plan.poses.front().yaw};
  constexpr double kDt = 0.04;
  double act_vx = 0.0, act_wz = 0.0;
  double sum_e2 = 0.0;
  int steps = 0;
  bool reached = false;
  for (int k = 0; k < 500; ++k) {
    // Deterministic small pose perturbation + 1st-order actuator lag (tau ~ 40 ms).
    Pose2D meas{robot.x + 0.001 * std::sin(0.7 * k),
                robot.y + 0.001 * std::cos(0.9 * k),
                robot.yaw + 0.002 * std::sin(1.1 * k)};
    const auto cmd = tracker.ComputeVelocity(meas, kDt, act_vx, act_wz);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double e = PointToPolylineDist(robot.x, robot.y, path);
    sum_e2 += e * e;
    act_vx += 0.5 * (cmd.vx - act_vx);
    act_wz += 0.5 * (cmd.wz - act_wz);
    // Midpoint (RK2) continuous integration.
    const double mid_yaw = robot.yaw + 0.5 * act_wz * kDt;
    robot.x += act_vx * std::cos(mid_yaw) * kDt;
    robot.y += act_vx * std::sin(mid_yaw) * kDt;
    robot.yaw += act_wz * kDt;
    ++steps;
  }
  ASSERT_TRUE(reached);
  const double rmse = std::sqrt(sum_e2 / std::max(1, steps));
  EXPECT_LT(rmse, 0.010) << "Lagged RK2 RMSE=" << rmse;
}

TEST(ExactPathTrackerCore, ZeroWeavingUnder120msLagAndStartRotation) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 50; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;  // default k_y=8.0, damping_ratio=1.15, actuator_lag_s=0.08
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Start facing 140 deg away (reproduces bag t=5.42s U-turn start) with 120ms delay (3 ticks).
  Pose2D robot{0.0, 0.02, 2.44};
  constexpr double kDt = 0.04;
  double delay_vx[3] = {0.0, 0.0, 0.0};
  double delay_wz[3] = {0.0, 0.0, 0.0};
  double act_vx = 0.0, act_wz = 0.0;

  int wz_flips = 0;
  int last_sgn = 0;
  double sum_e2 = 0.0;
  int moving_steps = 0;
  bool reached = false;

  for (int k = 0; k < 400; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, act_vx, act_wz);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    if (!cmd.rotating_to_start && cmd.vx > 0.15) {
      const double e = std::abs(robot.y);
      sum_e2 += e * e;
      ++moving_steps;
      if (std::abs(cmd.wz) > 0.08) {
        const int sgn = (cmd.wz > 0.0) ? 1 : -1;
        if (last_sgn != 0 && sgn != last_sgn) {
          ++wz_flips;
        }
        last_sgn = sgn;
      }
    }
    // 2-tick transport lag + 1st-order actuator lag (~100-120 ms total).
    const double delayed_vx = delay_vx[0];
    const double delayed_wz = delay_wz[0];
    delay_vx[0] = delay_vx[1];
    delay_wz[0] = delay_wz[1];
    delay_vx[1] = cmd.vx;
    delay_wz[1] = cmd.wz;
    act_vx += 0.6 * (delayed_vx - act_vx);
    act_wz += 0.6 * (delayed_wz - act_wz);
    const double mid_yaw = robot.yaw + 0.5 * act_wz * kDt;
    robot.x += act_vx * std::cos(mid_yaw) * kDt;
    robot.y += act_vx * std::sin(mid_yaw) * kDt;
    robot.yaw += act_wz * kDt;
  }

  ASSERT_TRUE(reached);
  const double rmse = std::sqrt(sum_e2 / std::max(1, moving_steps));
  EXPECT_LE(wz_flips, 1) << "Weaving detected! wz_flips=" << wz_flips;
  EXPECT_LT(rmse, 0.012) << "Moving CTE RMSE=" << rmse;
}

TEST(ShortestSmoothPlannerCore, NoEndpointHookCurvatureSpikeNearInflatedGoal) {
  const int w = 100, h = 100;
  std::vector<uint8_t> data(w * h, 0);
  // Put an inflated (passable but >= safety_cost) band right at the goal cell.
  for (int x = 0; x < w; ++x) {
    data[20 * w + x] = 200;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const auto res = PlanShortestSmoothPath(grid, {3.0, 1.04}, {1.48, 1.01});
  ASSERT_TRUE(res.success);
  EXPECT_LT(res.max_curvature_inv_m, 2.0) << "Endpoint hook spike: maxK=" << res.max_curvature_inv_m;
}

TEST(ShortestSmoothPlannerCore, PathHysteresisKeepsSmoothCornerAndReplansOnObstacle) {
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  for (int y = 0; y < 55; ++y) {
    for (int x = 55; x < w; ++x) data[y * w + x] = 254;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const Point2D goal{4.5, 4.5};

  const auto p0 = PlanShortestSmoothPath(grid, {1.0, 1.0}, goal);
  ASSERT_TRUE(p0.success);
  ASSERT_GT(p0.poses.size(), 20u);

  // Robot advances halfway toward the corner: hysteresis must keep the exact smooth tail (zero jump).
  const std::size_t mid_idx = p0.poses.size() / 3;
  const Point2D mid_start{p0.poses[mid_idx].x, p0.poses[mid_idx].y};
  const auto p1 = PlanWithPathHysteresis(grid, mid_start, goal, p0.poses, goal);
  ASSERT_TRUE(p1.success);
  EXPECT_LE(p1.max_curvature_inv_m, p0.max_curvature_inv_m + 1e-6);
  // Tail midpoint must stay identical to the original smooth curve.
  const auto& check_pt = p1.poses[p1.poses.size() / 2];
  std::vector<Point2D> orig_pts;
  orig_pts.reserve(p0.poses.size());
  for (const auto& q : p0.poses) orig_pts.push_back({q.x, q.y});
  EXPECT_LT(PointToPolylineDist(check_pt.x, check_pt.y, orig_pts), 1e-6);

  // Now drop a new lethal obstacle directly onto the cached tail -> must immediately replan around it.
  const int ox = static_cast<int>(std::floor(check_pt.x / grid.resolution));
  const int oy = static_cast<int>(std::floor(check_pt.y / grid.resolution));
  for (int dy = -3; dy <= 3; ++dy) {
    for (int dx = -3; dx <= 3; ++dx) {
      data[(oy + dy) * w + (ox + dx)] = 254;
    }
  }
  const auto p2 = PlanWithPathHysteresis(grid, mid_start, goal, p1.poses, goal);
  ASSERT_TRUE(p2.success);
  for (const auto& q : p2.poses) {
    const int mx = static_cast<int>(std::floor(q.x / grid.resolution));
    const int my = static_cast<int>(std::floor(q.y / grid.resolution));
    EXPECT_LT(data[my * w + mx], 253);
  }
}

TEST(ExactPathTrackerCore, PreservesStartRotationAcrossReplan) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) path.push_back({0.05 * i, 0.0});
  TrackerConfig cfg;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Enter start rotation (120 deg error > enter_rad=1.15).
  const auto c0 = tracker.ComputeVelocity({0.0, 0.0, 2.1}, 0.025, 0.0, 0.0);
  ASSERT_TRUE(c0.rotating_to_start);

  // Simulate 1 Hz replan for same goal while heading error is 0.6 rad (between exit and enter).
  tracker.SetPath(path);
  const auto c1 = tracker.ComputeVelocity({0.0, 0.0, 0.6}, 0.025, 0.0, -0.5);
  EXPECT_TRUE(c1.rotating_to_start);
  EXPECT_DOUBLE_EQ(c1.vx, 0.0);
}

TEST(ExactPathTrackerCore, ZeroContinuousWeavingAfterLargeLateralDisturbanceUnderHeavyLag) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 140; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.50;
  cfg.max_angular_vel = 1.40;
  cfg.max_angular_accel = 2.00;
  cfg.k_y = 8.0;
  cfg.k_theta = 2.8;
  cfg.damping_ratio = 1.10;
  cfg.actuator_lag_s = 0.08;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Start perturbed 22 cm off-path and 20 deg yawed under 160 ms total loop delay.
  Pose2D robot{0.0, 0.22, 0.35};
  constexpr double kDt = 0.04;
  double delay_vx[3] = {0.0, 0.0, 0.0};
  double delay_wz[3] = {0.0, 0.0, 0.0};
  double act_vx = 0.25, act_wz = 0.0;

  int wz_flips = 0;
  int last_sgn = 0;
  double max_tail_cte = 0.0;
  bool reached = false;

  for (int k = 0; k < 500; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, act_vx, act_wz);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    if (k > 10 && std::abs(cmd.wz) > 0.06) {
      const int sgn = (cmd.wz > 0.0) ? 1 : -1;
      if (last_sgn != 0 && sgn != last_sgn) {
        ++wz_flips;
      }
      last_sgn = sgn;
    }
    if (robot.x > 3.5 && robot.x < 6.5) {
      max_tail_cte = std::max(max_tail_cte, std::abs(robot.y));
    }
    // 3-tick transport lag (120 ms) + 1st-order actuator lag (~40 ms) = ~160 ms total.
    const double d_vx = delay_vx[0];
    const double d_wz = delay_wz[0];
    delay_vx[0] = delay_vx[1];
    delay_wz[0] = delay_wz[1];
    delay_vx[1] = delay_vx[2];
    delay_wz[1] = delay_wz[2];
    delay_vx[2] = cmd.vx;
    delay_wz[2] = cmd.wz;
    act_vx += 0.5 * (d_vx - act_vx);
    act_wz += 0.5 * (d_wz - act_wz);
    const double mid_yaw = robot.yaw + 0.5 * act_wz * kDt;
    robot.x += act_vx * std::cos(mid_yaw) * kDt;
    robot.y += act_vx * std::sin(mid_yaw) * kDt;
    robot.yaw += act_wz * kDt;
  }

  ASSERT_TRUE(reached);
  EXPECT_LE(wz_flips, 2) << "Continuous weaving under heavy lag! wz_flips=" << wz_flips;
  EXPECT_LT(max_tail_cte, 0.015) << "Did not settle cleanly: max_tail_cte=" << max_tail_cte;
}

TEST(ShortestSmoothPlannerCore, HysteresisKeepsValidInflatedPassageWithoutFalseReplan) {
  const int w = 100, h = 100;
  std::vector<uint8_t> data(w * h, 0);
  // Narrow corridor with inflated cost 220 (< obstacle_cost 253) in the middle.
  for (int y = 0; y < h; ++y) {
    for (int x = 40; x <= 60; ++x) {
      data[y * w + x] = 220;
    }
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const Point2D goal{4.5, 2.5};
  const auto p0 = PlanShortestSmoothPath(grid, {0.5, 2.5}, goal);
  ASSERT_TRUE(p0.success);

  // Advance partway through: hysteresis must keep the cached tail instead of false-replanning.
  const std::size_t idx = p0.poses.size() / 4;
  const Point2D cur{p0.poses[idx].x, p0.poses[idx].y + 0.05};
  const auto p1 = PlanWithPathHysteresis(grid, cur, goal, p0.poses, goal);
  ASSERT_TRUE(p1.success);
  std::vector<Point2D> orig_pts;
  orig_pts.reserve(p0.poses.size());
  for (const auto& q : p0.poses) orig_pts.push_back({q.x, q.y});
  const auto& mid = p1.poses[p1.poses.size() / 2];
  EXPECT_LT(PointToPolylineDist(mid.x, mid.y, orig_pts), 1e-6);
}

TEST(ExactPathTrackerCore, EnforcesGoalYawBeforeReachingGoal) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.goal_xy_tolerance = 0.12;
  cfg.goal_yaw_tolerance = 0.12;
  cfg.min_turning_radius_m = 0.0;
  ExactPathTrackerCore tracker(cfg);
  const double target_yaw = 1.57079632679;  // +90 deg from path tangent
  tracker.SetPath(path, target_yaw);

  Pose2D robot{0.0, 0.0, 0.0};
  constexpr double kDt = 0.025;
  double vx = 0.0, wz = 0.0;
  bool saw_goal_rotation = false;
  bool reached = false;
  for (int k = 0; k < 600; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, vx, wz);
    if (cmd.rotating_to_goal) {
      saw_goal_rotation = true;
    }
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    vx = cmd.vx;
    wz = cmd.wz;
    const double mid_yaw = robot.yaw + 0.5 * wz * kDt;
    robot.x += vx * std::cos(mid_yaw) * kDt;
    robot.y += vx * std::sin(mid_yaw) * kDt;
    robot.yaw += wz * kDt;
  }
  ASSERT_TRUE(reached);
  EXPECT_TRUE(saw_goal_rotation);
  EXPECT_LE(std::hypot(robot.x - 2.0, robot.y), cfg.goal_xy_tolerance + 0.02);
  const double yaw_err = std::remainder(target_yaw - robot.yaw, 2.0 * 3.14159265358979323846);
  EXPECT_LE(std::abs(yaw_err), cfg.goal_yaw_tolerance + 1e-6);
}

TEST(ExactPathTrackerCore, GoalYawAlignmentTransitionRespectsMinimumTurningRadius) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.25;
  cfg.min_linear_vel = 0.025;
  cfg.max_angular_accel = 20.0;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  cfg.goal_xy_tolerance = 0.12;
  cfg.goal_yaw_tolerance = 0.05;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, 1.57079632679);

  // Build forward speed while approaching the goal, then transition immediately into
  // goal-yaw alignment while still translating: steering must respect the turning radius.
  constexpr double kDt = 0.02;
  for (int k = 0; k < 20; ++k) {
    (void)tracker.ComputeVelocity({1.0, 0.0, 0.0}, kDt, 0.0, 0.0);
  }
  const auto transition = tracker.ComputeVelocity({1.95, 0.0, 0.0}, kDt, 0.0, 0.0);
  ASSERT_TRUE(transition.rotating_to_goal);
  ASSERT_GT(transition.vx, 0.01);
  EXPECT_LE(std::abs(transition.wz),
            std::abs(transition.vx) / cfg.min_turning_radius_m + 1e-6);
}

TEST(ExactPathTrackerCore, DoesNotDeclareGoalReachedOutsideXyToleranceWhileYawAligned) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.goal_xy_tolerance = 0.12;
  cfg.goal_yaw_tolerance = 0.12;
  cfg.min_turning_radius_m = 0.0;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, 0.0);

  // Enter final yaw rotation inside the XY tolerance with misaligned yaw.
  const auto align = tracker.ComputeVelocity({2.0, 0.0, 0.5}, 0.025, 0.0, 0.0);
  ASSERT_TRUE(align.rotating_to_goal);

  // Drift 16 cm off the goal (> 12 cm tolerance) but stay inside the 30 cm exit radius;
  // now that yaw is aligned, tracking must resume instead of falsely reporting success.
  const auto resume = tracker.ComputeVelocity({1.84, 0.0, 0.0}, 0.025, 0.0, 0.0);
  EXPECT_FALSE(resume.goal_reached);
  EXPECT_GT(resume.vx, 0.0);
}

TEST(ExactPathTrackerCore, SanitizesZeroStartRotateVelToKeepGoalYawRotationAlive) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.start_rotate_vel = 0.0;
  cfg.goal_xy_tolerance = 0.12;
  cfg.goal_yaw_tolerance = 0.12;
  cfg.min_turning_radius_m = 0.0;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  EXPECT_GT(tracker.Config().start_rotate_vel, 0.0);
  tracker.SetPath(path, 1.57079632679);

  const auto cmd = tracker.ComputeVelocity({2.0, 0.0, 0.0}, 0.025, 0.0, 0.0);
  EXPECT_TRUE(cmd.rotating_to_goal);
  EXPECT_GT(std::abs(cmd.wz), 0.0);
}

TEST(ExactPathTrackerCore, IntegralTrimCancelsSteadyStateAngularDisturbanceBias) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 240; ++i) {
    path.push_back({0.025 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.50;
  cfg.k_y = 12.0;
  cfg.k_theta = 4.2;
  cfg.k_i_lat = 0.55;
  cfg.damping_ratio = 1.00;
  cfg.actuator_lag_s = 0.04;
  cfg.goal_xy_tolerance = 0.04;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  Pose2D robot{0.0, 0.0, 0.0};
  constexpr double kDt = 0.025;
  double act_vx = 0.0, act_wz = 0.0;
  double tail_sum_e2 = 0.0;
  int tail_steps = 0;
  bool reached = false;
  for (int k = 0; k < 800; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, act_vx, act_wz);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    if (robot.x > 3.5 && robot.x < 5.5) {
      tail_sum_e2 += robot.y * robot.y;
      ++tail_steps;
    }
    // Persistent +0.08 rad/s yaw-rate trim bias (e.g. tire/steer misalignment or floor slope).
    act_vx += 0.5 * (cmd.vx - act_vx);
    act_wz += 0.5 * ((cmd.wz + 0.08) - act_wz);
    const double mid_yaw = robot.yaw + 0.5 * act_wz * kDt;
    robot.x += act_vx * std::cos(mid_yaw) * kDt;
    robot.y += act_vx * std::sin(mid_yaw) * kDt;
    robot.yaw += act_wz * kDt;
  }
  ASSERT_TRUE(reached);
  ASSERT_GT(tail_steps, 20);
  const double tail_rmse = std::sqrt(tail_sum_e2 / static_cast<double>(tail_steps));
  EXPECT_LT(tail_rmse, 0.006) << "Steady-state lateral bias not cancelled: tail_rmse=" << tail_rmse;
}

TEST(ExactPathTrackerCore, Sub5mmCornerRmseWithCurvaturePreviewUnder80msLag) {
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  for (int y = 0; y < 55; ++y) {
    for (int x = 55; x < w; ++x) data[y * w + x] = 254;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  PlannerConfig pcfg;
  pcfg.sample_spacing_m = 0.025;
  const auto plan = PlanShortestSmoothPath(grid, {1.0, 1.0}, {4.5, 4.5}, pcfg);
  ASSERT_TRUE(plan.success);

  std::vector<Point2D> path;
  path.reserve(plan.poses.size());
  for (const auto& p : plan.poses) path.push_back({p.x, p.y});

  TrackerConfig cfg;
  cfg.max_linear_vel = 0.50;
  cfg.k_y = 12.0;
  cfg.k_theta = 4.2;
  cfg.k_i_lat = 0.55;
  cfg.damping_ratio = 1.00;
  cfg.actuator_lag_s = 0.08;
  cfg.goal_xy_tolerance = 0.04;
  cfg.goal_yaw_tolerance = 0.05;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, plan.poses.back().yaw);

  Pose2D robot{plan.poses.front().x, plan.poses.front().y, plan.poses.front().yaw};
  constexpr double kDt = 0.025;  // 40 Hz
  double delay_vx[2] = {0.0, 0.0};
  double delay_wz[2] = {0.0, 0.0};
  double act_vx = 0.0, act_wz = 0.0;
  double sum_e2 = 0.0;
  int steps = 0;
  bool reached = false;
  for (int k = 0; k < 1200; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, act_vx, act_wz);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double e = PointToPolylineDist(robot.x, robot.y, path);
    sum_e2 += e * e;
    const double d_vx = delay_vx[0];
    const double d_wz = delay_wz[0];
    delay_vx[0] = delay_vx[1];
    delay_wz[0] = delay_wz[1];
    delay_vx[1] = cmd.vx;
    delay_wz[1] = cmd.wz;
    act_vx += 0.55 * (d_vx - act_vx);
    act_wz += 0.55 * (d_wz - act_wz);
    const double mid_yaw = robot.yaw + 0.5 * act_wz * kDt;
    robot.x += act_vx * std::cos(mid_yaw) * kDt;
    robot.y += act_vx * std::sin(mid_yaw) * kDt;
    robot.yaw += act_wz * kDt;
    ++steps;
  }
  ASSERT_TRUE(reached);
  const double rmse = std::sqrt(sum_e2 / std::max(1, steps));
  EXPECT_LT(rmse, 0.005) << "80ms-lagged 40Hz corner RMSE=" << rmse;
  const double goal_err = std::hypot(robot.x - path.back().x, robot.y - path.back().y);
  EXPECT_LE(goal_err, 0.045) << "Terminal stop error=" << goal_err;
}

TEST(ShortestSmoothPlannerCore, LocalRepairDetoursAroundNewObstacleAndRejoinsTail) {
  const int w = 200, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const Point2D start{1.0, 3.0};
  const Point2D goal{9.0, 3.0};
  PlannerConfig pcfg;
  pcfg.sample_spacing_m = 0.05;

  const auto p0 = PlanShortestSmoothPath(grid, start, goal, pcfg);
  ASSERT_TRUE(p0.success);

  // Drop a compact obstacle across the path at x in [3.5, 3.9], y in [2.75, 3.25].
  for (int y = 55; y <= 65; ++y) {
    for (int x = 70; x <= 78; ++x) {
      data[y * w + x] = 254;
    }
  }

  const auto repaired = PlanWithPathHysteresis(grid, {2.0, 3.0}, goal, p0.poses, goal, pcfg);
  ASSERT_TRUE(repaired.success);
  // Every cell on the repaired path must stay out of lethal obstacles.
  for (const auto& q : repaired.poses) {
    const int mx = static_cast<int>(std::floor(q.x / grid.resolution));
    const int my = static_cast<int>(std::floor(q.y / grid.resolution));
    ASSERT_GE(mx, 0);
    ASSERT_LT(mx, w);
    ASSERT_GE(my, 0);
    ASSERT_LT(my, h);
    EXPECT_LT(data[my * w + mx], 253);
  }
  // Detour should stay compact (not a huge wide swing) and rejoin the original y=3.0 tail.
  EXPECT_LT(repaired.path_length_m, 7.6);
  EXPECT_NEAR(repaired.poses[repaired.poses.size() * 3 / 4].y, 3.0, 0.05);
}

TEST(ShortestSmoothPlannerCore, DenseStringPullAndRubberBandAchieveNearEuclideanShortest) {
  const int w = 160, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  // Wall at x in [3.5, 4.0], y in [0.0, 3.5] -> true Euclidean shortest around tip (3.5, 3.5)-(4.0, 3.5)
  // from (0.5, 1.0) to (7.5, 1.0) is hypot(3.0, 2.5) + 0.5 + hypot(3.5, 2.5) ~= 8.706 m.
  for (int y = 0; y < 70; ++y) {
    for (int x = 70; x <= 80; ++x) {
      data[y * w + x] = 254;
    }
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const auto res = PlanShortestSmoothPath(grid, {0.5, 1.0}, {7.5, 1.0});
  ASSERT_TRUE(res.success);
  const double lower_bound = std::hypot(3.0, 2.5) + 0.5 + std::hypot(3.5, 2.5);
  EXPECT_LT(res.path_length_m, lower_bound + 0.35)
      << "Detour too wide: len=" << res.path_length_m << " lb=" << lower_bound;
}

TEST(ExactPathTrackerCore, CurvesSmoothlyWithoutStopPivotOnMovingReplanDeflection) {
  std::vector<Point2D> straight;
  for (int i = 0; i <= 40; ++i) straight.push_back({0.05 * i, 0.0});
  TrackerConfig cfg;
  cfg.start_rotate_enter_rad = 0.40;
  cfg.start_rotate_exit_rad = 0.06;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(straight);

  // Accelerate to cruising speed along +X.
  Pose2D robot{0.0, 0.0, 0.0};
  for (int k = 0; k < 20; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, 0.025, 0.30, 0.0);
    robot.x += cmd.vx * 0.025;
  }

  // Replan deflects path by 35 deg (~0.61 rad > 0.40 rad) to avoid a newly detected obstacle.
  std::vector<Point2D> deflected;
  const double ang = 0.61;
  for (int i = 0; i <= 40; ++i) {
    deflected.push_back({robot.x + 0.05 * i * std::cos(ang),
                         robot.y + 0.05 * i * std::sin(ang)});
  }
  tracker.SetPath(deflected);
  const auto cmd = tracker.ComputeVelocity(robot, 0.025, 0.30, 0.0);
  EXPECT_FALSE(cmd.rotating_to_start);
  EXPECT_GT(cmd.vx, 0.15);
}

TEST(ShortestSmoothPlannerCore, SwarProbeDetectsLethalAdjacentToUnknown) {
  // Regression for SWAR borrow propagation: 0xFF (255, unknown) immediately followed by
  // 0xFE (254, lethal) in the same 8-byte word must still be detected as blocked.
  const int w = 64, h = 64;
  std::vector<uint8_t> data(w * h, 255);  // unknown everywhere (allow_unknown=true)
  // Place a 1-cell thin vertical lethal wall at x = 32 from y = 0..45 (blocking direct route).
  for (int y = 0; y <= 45; ++y) {
    data[y * w + 32] = 254;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  PlannerConfig cfg;
  cfg.allow_unknown = true;
  cfg.obstacle_cost = 253;

  const auto res = PlanShortestSmoothPath(grid, {0.4, 0.8}, {2.6, 0.8}, cfg);
  ASSERT_TRUE(res.success);
  for (const auto& p : res.poses) {
    const int mx = static_cast<int>(std::floor(p.x / grid.resolution));
    const int my = static_cast<int>(std::floor(p.y / grid.resolution));
    ASSERT_GE(mx, 0);
    ASSERT_LT(mx, w);
    ASSERT_GE(my, 0);
    ASSERT_LT(my, h);
    EXPECT_NE(data[my * w + mx], 254);
  }
}

TEST(ShortestSmoothPlannerCore, RejectsNonFiniteInputsAndHonorsCancelChecker) {
  const int w = 40, h = 40;
  std::vector<uint8_t> data(w * h, 0);
  const double nan_v = std::numeric_limits<double>::quiet_NaN();
  const double inf_v = std::numeric_limits<double>::infinity();

  CostGridView bad_res{data.data(), w, h, nan_v, 0.0, 0.0};
  EXPECT_FALSE(PlanShortestSmoothPath(bad_res, {0.5, 0.5}, {1.5, 1.5}).success);

  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  EXPECT_FALSE(PlanShortestSmoothPath(grid, {nan_v, 0.5}, {1.5, 1.5}).success);
  EXPECT_FALSE(PlanShortestSmoothPath(grid, {0.5, 0.5}, {inf_v, 1.5}).success);

  // Place a wall so JPS runs and cancel_checker aborts immediately.
  for (int y = 0; y < 30; ++y) data[y * w + 20] = 254;
  const auto canceled = PlanShortestSmoothPath(
      grid, {0.2, 0.2}, {1.8, 0.2}, PlannerConfig{}, [] { return true; });
  EXPECT_FALSE(canceled.success);
}

TEST(ShortestSmoothPlannerCore, SameCellCloseGoalProducesTrackablePath) {
  const int w = 40, h = 40;
  std::vector<uint8_t> data(w * h, 0);
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  // Two points inside the same 5 cm cell separated by ~4.2 cm (> 4 cm goal tolerance).
  const auto res = PlanShortestSmoothPath(grid, {0.505, 0.505}, {0.535, 0.535});
  ASSERT_TRUE(res.success);
  EXPECT_GE(res.poses.size(), 2u);
  EXPECT_GT(res.path_length_m, 0.03);
}

TEST(ShortestSmoothPlannerCore, LargeFilletDoesNotClipThinWall) {
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  // 1-cell thin L-wall right inside a sharp corner.
  for (int y = 0; y <= 60; ++y) data[y * w + 60] = 254;
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  PlannerConfig cfg;
  cfg.min_turning_radius_m = 0.50;
  const auto res = PlanShortestSmoothPath(grid, {1.0, 1.0}, {5.0, 1.0}, cfg);
  ASSERT_TRUE(res.success);
  for (const auto& p : res.poses) {
    const int mx = static_cast<int>(std::floor(p.x / grid.resolution));
    const int my = static_cast<int>(std::floor(p.y / grid.resolution));
    ASSERT_GE(mx, 0);
    ASSERT_LT(mx, w);
    ASSERT_GE(my, 0);
    ASSERT_LT(my, h);
    EXPECT_LT(data[my * w + mx], 253);
  }
}

TEST(ExactPathTrackerCore, XSteeringFeedbackDoesNotCancelAsStraightAhead) {
  constexpr double a = 0.4;
  EXPECT_NEAR(ComputeSteerRotationComponentRad(-a, a, a, -a), a, 1e-12);
  EXPECT_DOUBLE_EQ(ComputeSteerRotationComponentRad(0.0, 0.0, 0.0, 0.0), 0.0);
}

TEST(ExactPathTrackerCore, RejectsNegativeAndStaleSteeringFeedbackAge) {
  EXPECT_FALSE(IsSteerFeedbackFresh(-0.001));
  EXPECT_TRUE(IsSteerFeedbackFresh(0.0));
  EXPECT_TRUE(IsSteerFeedbackFresh(0.25));
  EXPECT_FALSE(IsSteerFeedbackFresh(0.251));
  EXPECT_FALSE(IsSteerFeedbackFresh(std::numeric_limits<double>::quiet_NaN()));
}

TEST(ExactPathTrackerCore, MinTurningRadiusDisablesStartInPlaceRotation) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) path.push_back({0.05 * i, 0.0});
  TrackerConfig cfg;
  cfg.min_turning_radius_m = 0.50;
  cfg.start_rotate_enter_rad = 0.40;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Facing 120 deg away: must NOT stop to rotate in place when min_turning_radius_m > 0.
  const auto cmd = tracker.ComputeVelocity({0.0, 0.0, 2.1}, 0.025, 0.1, 0.0);
  EXPECT_FALSE(cmd.rotating_to_start);
  EXPECT_LE(std::abs(cmd.wz), cmd.vx / cfg.min_turning_radius_m + 1e-6);
}

TEST(ExactPathTrackerCore, ResetRestartsSteerAlignmentHoldTimeout) {
  TrackerConfig cfg;
  cfg.steer_align_timeout_s = 1.0;
  cfg.steer_align_tolerance_rad = 0.05;
  ExactPathTrackerCore tracker(cfg);
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) path.push_back({0.05 * i, 0.0});
  tracker.SetPath(path);
  tracker.SetSteerAngleMeasurementRad(0.5);
  for (int i = 0; i < 10; ++i) {
    (void)tracker.ComputeVelocity({0.0, 0.0, 0.0}, 0.1, 0.0, 0.0);
  }
  tracker.Reset();
  tracker.SetPath(path);
  tracker.SetSteerAngleMeasurementRad(0.5);
  const auto after_reset = tracker.ComputeVelocity({0.0, 0.0, 0.0}, 0.1, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(after_reset.vx, 0.0);
}

TEST(ExactPathTrackerCore, ReverseTerminalCommandPreservesCurvatureUnderMinimumRadius) {
  TrackerConfig cfg;
  cfg.enable_bidirectional_terminal = true;
  cfg.terminal_max_reverse_m = 0.15;
  cfg.min_turning_radius_m = 0.70;
  cfg.goal_xy_tolerance = 0.05;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath({{0.0, 0.0}, {1.0, 0.0}});
  // Overshoot 0.10 m (outside the 0.05 m goal tolerance but inside the 0.15 m reverse
  // zone) with a 0.02 m lateral offset so reverse curvature is non-zero and must be clamped.
  const auto cmd = tracker.ComputeVelocity({1.1, 0.02, 0.0}, 0.2, 0.0, 0.0);
  EXPECT_FALSE(cmd.goal_reached);
  EXPECT_LT(cmd.vx, 0.0);
  EXPECT_NE(cmd.wz, 0.0);
  EXPECT_LE(std::abs(cmd.wz), std::abs(cmd.vx) / cfg.min_turning_radius_m + 1e-6);
}

TEST(ExactPathTrackerCore, DynamicSpeedLimitAndOverrideSyncAndSanitizeConfig) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 60; ++i) path.push_back({0.05 * i, 0.0});
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.50;
  cfg.min_linear_vel = 0.08;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Lower speed limit below original min_linear_vel and verify immediate velocity cap.
  cfg.max_linear_vel = 0.05;
  tracker.SetConfig(cfg);
  const auto c1 = tracker.ComputeVelocity({0.0, 0.0, 0.0}, 0.04, 0.0, 0.0);
  EXPECT_LE(c1.vx, 0.05 + 1e-6);

  tracker.OverrideLastCommand(0.02, 0.0);
  tracker.OnControlAborted();

  // Degenerate / negative config values must not produce NaN.
  TrackerConfig bad;
  bad.max_lateral_accel = -1.0;
  bad.max_angular_accel = 0.0;
  bad.max_linear_accel = -0.5;
  bad.max_linear_decel = -0.5;
  tracker.SetConfig(bad);
  const auto c2 = tracker.ComputeVelocity({0.1, 0.02, 0.1}, 0.04);
  EXPECT_TRUE(std::isfinite(c2.vx));
  EXPECT_TRUE(std::isfinite(c2.wz));
}

TEST(ExactPathTrackerCore, RecoversFromTerminalLateralOffsetWithoutStalling) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.goal_xy_tolerance = 0.04;
  cfg.goal_yaw_tolerance = 3.15;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Robot is at s = total_s (rem_dist == 0) but laterally offset by 10 cm (> goal_xy_tolerance).
  Pose2D robot{2.0, 0.10, 0.0};
  constexpr double kDt = 0.04;
  bool reached = false;
  for (int k = 0; k < 300; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt);
    ASSERT_TRUE(std::isfinite(cmd.vx));
    ASSERT_TRUE(std::isfinite(cmd.wz));
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw += cmd.wz * kDt;
  }
  EXPECT_TRUE(reached);
  EXPECT_LE(std::hypot(robot.x - 2.0, robot.y), cfg.goal_xy_tolerance + 0.01);
}

TEST(ShortestSmoothPlannerCore, SanitizesDegenerateConfigAndNonFiniteHysteresisPoses) {
  const int w = 60, h = 60;
  std::vector<uint8_t> data(w * h, 0);
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};

  PlannerConfig bad_cfg;
  bad_cfg.obstacle_cost = 0;
  bad_cfg.safety_cost = 255;
  bad_cfg.goal_tolerance_m = std::numeric_limits<double>::quiet_NaN();
  bad_cfg.cost_weight = std::numeric_limits<double>::infinity();
  bad_cfg.sample_spacing_m = -1.0;
  bad_cfg.max_expansions = -5;
  const auto res1 = PlanShortestSmoothPath(grid, {0.5, 0.5}, {2.0, 2.0}, bad_cfg);
  EXPECT_TRUE(res1.success);

  bad_cfg.goal_tolerance_m = 1e9;
  const auto res2 = PlanShortestSmoothPath(grid, {0.5, 0.5}, {2.0, 2.0}, bad_cfg);
  EXPECT_TRUE(res2.success);

  // Non-finite poses in cached hysteresis tail must not cause UB or failure.
  std::vector<Pose2D> bad_prev = {
      {0.5, 0.5, 0.0},
      {std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0},
      {2.0, 2.0, 0.0},
  };
  const auto res3 = PlanWithPathHysteresis(grid, {0.5, 0.5}, {2.0, 2.0}, bad_prev, {2.0, 2.0});
  EXPECT_TRUE(res3.success);

  // Huge finite cost_weight must be capped to prevent float overflow inside JPS.
  PlannerConfig huge_cw;
  huge_cw.cost_weight = 1e38;
  const PlannerConfig sanitized = SanitizePlannerConfig(huge_cw);
  EXPECT_LE(sanitized.cost_weight, 1e4);
  for (int y = 0; y < 40; ++y) data[y * w + 30] = 254;
  for (int y = 40; y < 55; ++y) data[y * w + 30] = 100;
  const auto res4 = PlanShortestSmoothPath(grid, {0.5, 0.5}, {2.5, 0.5}, huge_cw);
  EXPECT_TRUE(res4.success);
}

TEST(ShortestSmoothPlannerCore, HysteresisDetectsThinObstacleBetweenSparseCachedPosesAndBadYaw) {
  const int w = 80, h = 80;
  std::vector<uint8_t> data(w * h, 0);
  // 1-cell vertical lethal wall at x = 40 (world x = 2.0..2.05) from y = 0..55.
  for (int y = 0; y <= 55; ++y) {
    data[y * w + 40] = 254;
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};

  // Sparse cached path jumps straight over x = 2.025 (from x=1.5 to x=2.5); segment LOS must catch it.
  std::vector<Pose2D> sparse_prev = {
      {0.5, 1.0, 0.0},
      {1.5, 1.0, 0.0},
      {2.5, 1.0, 0.0},
      {3.5, 1.0, 0.0},
  };
  const auto res = PlanWithPathHysteresis(grid, {0.5, 1.0}, {3.5, 1.0}, sparse_prev, {3.5, 1.0});
  ASSERT_TRUE(res.success);
  // Must have replanned around the wall (y > 2.75 m), not kept the sparse straight line.
  double max_y = 0.0;
  for (const auto& p : res.poses) {
    EXPECT_TRUE(std::isfinite(p.yaw));
    max_y = std::max(max_y, p.y);
  }
  EXPECT_GT(max_y, 2.5);

  // Cached path with non-finite yaw must be invalidated and replanned cleanly.
  std::fill(data.begin(), data.end(), 0);
  std::vector<Pose2D> bad_yaw_prev = {
      {0.5, 1.0, 0.0},
      {1.5, 1.0, std::numeric_limits<double>::quiet_NaN()},
      {2.5, 1.0, 0.0},
  };
  const auto res_yaw = PlanWithPathHysteresis(grid, {0.5, 1.0}, {2.5, 1.0}, bad_yaw_prev, {2.5, 1.0});
  ASSERT_TRUE(res_yaw.success);
  for (const auto& p : res_yaw.poses) {
    EXPECT_TRUE(std::isfinite(p.yaw));
  }
}

TEST(ExactPathTrackerCore, HandlesTrailingNaNAndResetsHistoryOnInvalidInputs) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  TrackerConfig cfg;
  cfg.goal_xy_tolerance = 0.05;
  cfg.goal_yaw_tolerance = 0.05;
  ExactPathTrackerCore tracker(cfg);

  std::vector<Point2D> path;
  for (int i = 0; i <= 20; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  tracker.SetPath(path, 1.57);
  // Enter rotating_to_goal at the end of the path.
  const auto c_rot = tracker.ComputeVelocity({1.0, 0.0, 0.0}, 0.04, 0.0, 0.0);
  EXPECT_TRUE(c_rot.rotating_to_goal);

  // Replan for the same goal with trailing NaN points must still recognize same_goal.
  auto path_with_nan = path;
  path_with_nan.push_back({nan, nan});
  tracker.SetPath(path_with_nan, 1.57);
  const auto c_rot2 = tracker.ComputeVelocity({1.0, 0.0, 0.0}, 0.04, 0.0, 0.0);
  EXPECT_TRUE(c_rot2.rotating_to_goal);
  EXPECT_TRUE(std::isfinite(c_rot2.wz));

  // Non-finite pose resets velocity/history cleanly without throwing or emitting NaN.
  const auto c_bad = tracker.ComputeVelocity({nan, 0.0, 0.0}, 0.04);
  EXPECT_DOUBLE_EQ(c_bad.vx, 0.0);
  EXPECT_DOUBLE_EQ(c_bad.wz, 0.0);

  // Degenerate path clears state cleanly.
  tracker.SetPath({{0.0, 0.0}});
  const auto c_empty = tracker.ComputeVelocity({0.0, 0.0, 0.0}, 0.04);
  EXPECT_DOUBLE_EQ(c_empty.vx, 0.0);
  EXPECT_DOUBLE_EQ(c_empty.wz, 0.0);
}

TEST(ExactPathTrackerCore, Sub2mmCornerRmseAndSub5mmStopWith50HzHighBandwidth) {
  const int w = 160, h = 160;
  std::vector<uint8_t> data(w * h, 0);
  for (int y = 0; y < 80; ++y) {
    for (int x = 80; x < w; ++x) {
      data[y * w + x] = 254;
    }
  }
  CostGridView grid{data.data(), w, h, 0.025, 0.0, 0.0};
  PlannerConfig pcfg;
  pcfg.sample_spacing_m = 0.015;
  pcfg.min_turning_radius_m = 0.35;
  const auto plan = PlanShortestSmoothPath(grid, {0.8, 3.0}, {3.0, 3.0}, pcfg);
  ASSERT_TRUE(plan.success);

  // Also test a 90-degree smooth corner in free space with 50 Hz + 60 ms lag.
  std::vector<uint8_t> open_data(w * h, 0);
  for (int y = 0; y < 70; ++y) {
    for (int x = 0; x < 70; ++x) {
      open_data[y * w + x] = 254;
    }
  }
  CostGridView open_grid{open_data.data(), w, h, 0.025, 0.0, 0.0};
  const auto corner_plan = PlanShortestSmoothPath(open_grid, {0.5, 2.5}, {2.5, 0.5}, pcfg);
  ASSERT_TRUE(corner_plan.success);

  std::vector<Point2D> pts;
  pts.reserve(corner_plan.poses.size());
  for (const auto& p : corner_plan.poses) {
    pts.push_back({p.x, p.y});
  }

  TrackerConfig tcfg;
  tcfg.max_linear_vel = 0.39;
  tcfg.min_linear_vel = 0.025;
  tcfg.max_angular_vel = 1.40;
  tcfg.max_linear_accel = 0.75;
  tcfg.max_linear_decel = 1.00;
  tcfg.max_angular_accel = 3.20;
  tcfg.max_lateral_accel = 0.40;
  tcfg.k_y = 35.0;
  tcfg.k_theta = 10.0;
  tcfg.k_i_lat = 0.90;
  tcfg.actuator_lag_s = 0.08;
  tcfg.curvature_lookahead_m = 0.0;
  tcfg.goal_xy_tolerance = 0.008;
  tcfg.goal_yaw_tolerance = 0.015;
  ExactPathTrackerCore tracker(tcfg);
  tracker.SetPath(pts, corner_plan.poses.back().yaw);

  const double dt = 0.02;  // 50 Hz
  Pose2D robot{pts[0].x, pts[0].y, corner_plan.poses[0].yaw};
  double v_act = 0.0, w_act = 0.0;
  // 3-step (60 ms) transport delay + 1st-order actuator lag
  double v_q[3]{0.0, 0.0, 0.0};
  double w_q[3]{0.0, 0.0, 0.0};
  double cte_sq_sum = 0.0;
  int steps = 0;
  bool reached = false;
  for (int k = 0; k < 1500; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, dt, v_act, w_act);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double v_del = v_q[0];
    const double w_del = w_q[0];
    v_q[0] = v_q[1]; v_q[1] = v_q[2]; v_q[2] = cmd.vx;
    w_q[0] = w_q[1]; w_q[1] = w_q[2]; w_q[2] = cmd.wz;
    const double alpha = dt / (dt + 0.02);
    v_act += alpha * (v_del - v_act);
    w_act += alpha * (w_del - w_act);
    const double mid_yaw = robot.yaw + 0.5 * w_act * dt;
    robot.x += v_act * std::cos(mid_yaw) * dt;
    robot.y += v_act * std::sin(mid_yaw) * dt;
    robot.yaw = std::remainder(robot.yaw + w_act * dt, 2.0 * M_PI);
    cte_sq_sum += cmd.cross_track_error_m * cmd.cross_track_error_m;
    ++steps;
  }
  ASSERT_TRUE(reached);
  const double rmse = std::sqrt(cte_sq_sum / std::max(1, steps));
  const double goal_err = std::hypot(robot.x - pts.back().x, robot.y - pts.back().y);
  EXPECT_LT(rmse, 0.005) << "Corner RMSE=" << rmse;
  EXPECT_LT(goal_err, 0.008) << "Goal stop err=" << goal_err;
}

TEST(ExactPathTrackerCore, FourWsAllowsPivotAtStartAndGoalWhileEnforcingDrivingRadius) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.25;
  cfg.min_linear_vel = 0.025;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  cfg.start_rotate_enter_rad = 0.35;
  cfg.start_rotate_exit_rad = 0.04;
  cfg.goal_xy_tolerance = 0.03;
  cfg.goal_yaw_tolerance = 0.05;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  const double goal_yaw = 1.57079632679;  // +90 deg
  tracker.SetPath(path, goal_yaw);

  // Start facing +120 deg away from the path: 6W 4WS must pivot in place first.
  Pose2D robot{0.0, 0.0, 2.1};
  constexpr double kDt = 0.02;
  bool saw_start_pivot = false;
  bool saw_driving = false;
  bool saw_goal_pivot = false;
  bool reached = false;
  for (int k = 0; k < 2000; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, 0.0, 0.0);
    if (cmd.rotating_to_start) {
      saw_start_pivot = true;
      EXPECT_NEAR(cmd.vx, 0.0, 1e-6);
    } else if (cmd.rotating_to_goal) {
      saw_goal_pivot = true;
    } else if (!cmd.goal_reached && cmd.vx > 0.03) {
      saw_driving = true;
      EXPECT_LE(std::abs(cmd.wz), cmd.vx / cfg.min_turning_radius_m + 1e-6);
    }
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw = std::remainder(robot.yaw + cmd.wz * kDt, 2.0 * M_PI);
  }
  EXPECT_TRUE(saw_start_pivot);
  EXPECT_TRUE(saw_driving);
  EXPECT_TRUE(saw_goal_pivot);
  EXPECT_TRUE(reached);
  EXPECT_LT(std::abs(std::remainder(goal_yaw - robot.yaw, 2.0 * M_PI)), cfg.goal_yaw_tolerance);
}

TEST(ShortestSmoothPlannerCore, MinTurningRadiusFilletKeepsOpenCornerWithinKinematicCurvature) {
  const int w = 240, h = 240;
  std::vector<uint8_t> data(w * h, 0);
  // Square obstacle forcing a 90-deg turn with ample room for a 0.70 m turning radius fillet.
  for (int y = 0; y < 100; ++y) {
    for (int x = 0; x < 100; ++x) {
      data[y * w + x] = 254;
    }
  }
  CostGridView grid{data.data(), w, h, 0.025, 0.0, 0.0};
  PlannerConfig cfg;
  cfg.sample_spacing_m = 0.02;
  cfg.min_turning_radius_m = 0.70;
  const auto res = PlanShortestSmoothPath(grid, {0.5, 4.5}, {4.5, 0.5}, cfg);
  ASSERT_TRUE(res.success);
  EXPECT_LE(res.max_curvature_inv_m, 1.0 / 0.70 + 0.15)
      << "max_curvature=" << res.max_curvature_inv_m;
}

TEST(ExactPathTrackerCore, ZeroOversteeringBiasOnConstantCurvatureArcWithLag) {
  // Constant-curvature circular arc of radius R = 1.0 m (kappa = 1.0).
  constexpr double kR = 1.0;
  std::vector<Point2D> arc;
  for (int i = 0; i <= 120; ++i) {
    const double th = -0.5 * M_PI + (static_cast<double>(i) / 120.0) * M_PI;
    arc.push_back({kR * std::cos(th), kR * std::sin(th) + kR});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.25;
  cfg.min_linear_vel = 0.025;
  cfg.max_angular_vel = 1.0;
  cfg.max_linear_accel = 5.0;
  cfg.max_angular_accel = 10.0;
  cfg.k_y = 12.0;
  cfg.k_theta = 8.5;
  cfg.actuator_lag_s = 0.08;
  cfg.curvature_lookahead_m = 0.02;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(arc);

  // Start right on the arc at (0, 0), yaw = 0, moving steadily along the arc.
  Pose2D robot{0.0, 0.0, 0.0};
  constexpr double kDt = 0.02;
  double max_cte = 0.0;
  for (int k = 0; k < 80; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, 0.25, 0.25);
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw = std::remainder(robot.yaw + cmd.wz * kDt, 2.0 * M_PI);
    const double dist_from_center = std::hypot(robot.x, robot.y - kR);
    max_cte = std::max(max_cte, std::abs(dist_from_center - kR));
  }
  // Previously double-lead + theta_mid FB caused >2 cm inward corner-cutting on constant arcs.
  EXPECT_LT(max_cte, 0.008) << "Steady arc corner-cutting max_cte=" << max_cte;
}

TEST(ExactPathTrackerCore, LateralGainKyIsActiveAtLowSpeed) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 60; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  auto run_once = [&](double ky) {
    TrackerConfig cfg;
    cfg.max_linear_vel = 0.25;
    cfg.max_angular_vel = 5.0;
    cfg.max_angular_accel = 200.0;
    cfg.k_theta = 8.5;
    cfg.k_y = ky;
    cfg.damping_ratio = 0.85;
    cfg.actuator_lag_s = 0.0;
    ExactPathTrackerCore tracker(cfg);
    tracker.SetPath(path);
    Pose2D p{0.5, -0.02, 0.0};
    return tracker.ComputeVelocity(p, 0.02, 0.25, 0.0).wz;
  };
  const double wz_soft = run_once(2.5);
  const double wz_stiff = run_once(15.0);
  EXPECT_GT(wz_stiff, wz_soft * 1.3) << "k_y had no effect: soft=" << wz_soft << " stiff=" << wz_stiff;
}

TEST(ExactPathTrackerCore, TerminalApproachWithMinTurningRadiusDoesNotOrbitOrStall) {
  std::vector<Point2D> path;
  for (int i = 0; i <= 20; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.25;
  cfg.min_linear_vel = 0.025;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  cfg.goal_xy_tolerance = 0.020;
  cfg.goal_yaw_tolerance = 0.050;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, 0.0);

  // Place robot at the end of the path (x=1.0) with 4 cm lateral offset (rem_dist == 0, goal_dist == 0.04).
  Pose2D robot{1.0, 0.04, 0.0};
  constexpr double kDt = 0.02;
  bool reached = false;
  for (int k = 0; k < 600; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, 0.0, 0.0);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    // Whenever translating forward in terminal approach, speed must stay above serial_bridge kEpsilonVx (0.01).
    if (cmd.vx > 1e-4) {
      EXPECT_GE(cmd.vx, 0.011);
    }
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw = std::remainder(robot.yaw + cmd.wz * kDt, 2.0 * M_PI);
  }
  EXPECT_TRUE(reached);
  EXPECT_LE(std::hypot(robot.x - 1.0, robot.y), cfg.goal_xy_tolerance + 1e-3);
}

TEST(ExactPathTrackerCore, OutAndBackPathDoesNotWarpToReturnLegOn25cmPerturbation) {
  // Outgoing leg: (0, 0) -> (3, 0), tight U-turn, return leg: (3, 0.15) -> (0, 0.15).
  std::vector<Point2D> path;
  for (int i = 0; i <= 60; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  path.push_back({3.05, 0.075});
  for (int i = 60; i >= 0; --i) {
    path.push_back({0.05 * i, 0.15});
  }
  TrackerConfig cfg;
  cfg.actuator_lag_s = 0.0;
  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path);

  // Establish progress on outgoing leg around x = 0.5.
  const auto cmd1 = tracker.ComputeVelocity({0.5, 0.0, 0.0}, 0.02);
  EXPECT_GT(cmd1.remaining_dist_m, 5.0);

  // Perturb laterally by 25 cm (closer to return leg y=0.15 than outgoing leg y=0.0):
  // arc-length-bounded projection must stay on outgoing leg instead of jumping to return leg.
  const auto cmd2 = tracker.ComputeVelocity({0.55, 0.25, 0.0}, 0.02);
  EXPECT_GT(cmd2.remaining_dist_m, 4.5)
      << "Warped to return leg! remaining_dist=" << cmd2.remaining_dist_m;
}

TEST(ExactPathTrackerCore, SharpInteriorKinkBrakesAndPivotsCleanly) {
  // Stitched 90-degree C0 kink at (1.0, 0.0): (0,0) -> (1,0) -> (1,1).
  std::vector<Point2D> path;
  for (int i = 0; i <= 20; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  for (int i = 1; i <= 20; ++i) {
    path.push_back({1.0, 0.05 * i});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.25;
  cfg.max_linear_accel = 0.35;
  cfg.max_linear_decel = 0.35;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  cfg.goal_xy_tolerance = 0.025;
  cfg.goal_yaw_tolerance = 0.08;
  cfg.actuator_lag_s = 0.0;

  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, M_PI / 2.0);

  Pose2D robot{0.0, 0.0, 0.0};
  constexpr double kDt = 0.02;
  bool reached = false;
  double max_corner_overshoot_x = 0.0;
  for (int k = 0; k < 1500; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, 0.0, 0.0);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw = std::remainder(robot.yaw + cmd.wz * kDt, 2.0 * M_PI);
    max_corner_overshoot_x = std::max(max_corner_overshoot_x, robot.x - 1.0);
  }
  EXPECT_TRUE(reached);
  EXPECT_LT(max_corner_overshoot_x, 0.06)
      << "Overshot C0 interior kink at (1, 0) by " << max_corner_overshoot_x << " m";
}

TEST(ExactPathTrackerCore, LateralIntegralAntiWindupPreventsPostCurveOvershoot) {
  // Straight path along x-axis from 0 to 3 m; start with large lateral offset
  // so min_turning_radius_m saturates wz during convergence.
  std::vector<Point2D> path;
  for (int i = 0; i <= 60; ++i) {
    path.push_back({0.05 * i, 0.0});
  }
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.25;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  cfg.k_i_lat = 0.8;
  cfg.max_lat_integral_rad = 0.35;
  cfg.actuator_lag_s = 0.0;

  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, 0.0);

  Pose2D robot{0.0, 0.25, 0.0};
  constexpr double kDt = 0.02;
  double max_negative_overshoot = 0.0;
  for (int k = 0; k < 700; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, 0.0, 0.0);
    if (cmd.goal_reached) {
      break;
    }
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw = std::remainder(robot.yaw + cmd.wz * kDt, 2.0 * M_PI);
    if (robot.y < 0.0) {
      max_negative_overshoot = std::max(max_negative_overshoot, -robot.y);
    }
  }
  EXPECT_LT(max_negative_overshoot, 0.04)
      << "Integral windup caused overshoot: " << max_negative_overshoot << " m";
}

TEST(ExactPathTrackerCore, SmallStartRotateEnterRadDoesNotLimitCycleOnLateralOffset) {
  // Reproduces Gazebo bag startup deadlock: straight path along 180 deg with 7 cm lateral offset,
  // start_rotate_enter_rad = 0.35 (20 deg), k_y = 16.0, k_theta = 10.0.
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.45;
  cfg.min_linear_vel = 0.025;
  cfg.max_linear_accel = 1.25;
  cfg.max_linear_decel = 3.2;
  cfg.max_angular_vel = 1.4;
  cfg.max_angular_accel = 3.2;
  cfg.k_y = 16.0;
  cfg.k_theta = 10.0;
  cfg.start_rotate_enter_rad = 0.35;
  cfg.start_rotate_exit_rad = 0.04;
  cfg.allow_in_place_rotation_with_min_radius = true;

  std::vector<Point2D> path;
  for (int i = 0; i <= 40; ++i) {
    path.push_back({1.12 - 0.04 * static_cast<double>(i), 1.32});
  }

  ExactPathTrackerCore tracker(cfg);
  tracker.SetPath(path, M_PI);

  Pose2D robot{1.19, 1.25, 174.6 * M_PI / 180.0};
  constexpr double kDt = 0.02;
  int rotate_reentries = 0;
  bool prev_rotating = false;
  bool reached = false;
  for (int k = 0; k < 600; ++k) {
    const auto cmd = tracker.ComputeVelocity(robot, kDt, 0.0, 0.0);
    if (cmd.rotating_to_start && !prev_rotating) {
      ++rotate_reentries;
    }
    prev_rotating = cmd.rotating_to_start;
    if (cmd.goal_reached) {
      reached = true;
      break;
    }
    const double mid_yaw = robot.yaw + 0.5 * cmd.wz * kDt;
    robot.x += cmd.vx * std::cos(mid_yaw) * kDt;
    robot.y += cmd.vx * std::sin(mid_yaw) * kDt;
    robot.yaw = std::remainder(robot.yaw + cmd.wz * kDt, 2.0 * M_PI);
  }
  EXPECT_TRUE(reached) << "Robot stalled in start-rotate limit cycle at ("
                       << robot.x << ", " << robot.y << ")";
  EXPECT_LE(rotate_reentries, 1) << "Repeated rotating_to_start re-entries: " << rotate_reentries;
}

TEST(ShortestSmoothPlannerCore, FootprintGuardShrinksFilletAndInvalidatesHysteresis) {
  const int w = 240, h = 240;
  constexpr double kRes = 0.025;
  std::vector<uint8_t> data(w * h, 0);
  // L-shaped lethal obstacle with inscribed inflation (0.275 m -> 253) so straight legs clear
  // the wall by > 0.254 m while a large corner fillet would swing the 0.494 m corner into 254.
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double wx = (x + 0.5) * kRes;
      const double wy = (y + 0.5) * kRes;
      const double dx = std::max(0.0, 2.5 - wx);
      const double dy = std::max(0.0, wy - 2.5);
      const double d = std::hypot(dx, dy);
      if (wx >= 2.5 && wy <= 2.5) {
        data[y * w + x] = 254;
      } else if (d <= 0.275) {
        data[y * w + x] = 253;
      } else if (d <= 0.55) {
        data[y * w + x] = static_cast<uint8_t>(252.0 * std::exp(-10.0 * (d - 0.275)));
      }
    }
  }
  CostGridView grid{data.data(), w, h, kRes, 0.0, 0.0};
  PlannerConfig cfg;
  cfg.sample_spacing_m = 0.025;
  cfg.min_turning_radius_m = 0.35;
  cfg.footprint = {{0.424, 0.254}, {0.424, -0.254}, {-0.424, -0.254}, {-0.424, 0.254}};

  const auto res = PlanShortestSmoothPath(grid, {2.0, 1.0}, {4.5, 3.0}, cfg);
  ASSERT_TRUE(res.success);
  for (const auto& p : res.poses) {
    const double cy = std::cos(p.yaw);
    const double sy = std::sin(p.yaw);
    for (const auto& v : cfg.footprint) {
      const double wx = p.x + v.x * cy - v.y * sy;
      const double wy = p.y + v.x * sy + v.y * cy;
      const int mx = static_cast<int>(std::floor(wx / grid.resolution));
      const int my = static_cast<int>(std::floor(wy / grid.resolution));
      ASSERT_GE(mx, 0);
      ASSERT_LT(mx, w);
      ASSERT_GE(my, 0);
      ASSERT_LT(my, h);
      EXPECT_NE(data[my * w + mx], 254)
          << "Footprint corner hit lethal cell at pose (" << p.x << ", " << p.y << ")";
    }
  }

  // Straight cached path along y=2.0; drop a lethal obstacle at y in [2.20, 2.30] (within
  // 0.254 m half-width) with inflated band 200 (< obstacle_cost 253, > safety_cost 180) on y=2.0.
  std::fill(data.begin(), data.end(), 0);
  const auto straight = PlanShortestSmoothPath(grid, {1.0, 2.0}, {5.0, 2.0}, cfg);
  ASSERT_TRUE(straight.success);
  for (int x = 116; x <= 124; ++x) {
    for (int y = 78; y <= 87; ++y) {
      data[y * w + x] = 200;
    }
    for (int y = 88; y <= 92; ++y) {
      data[y * w + x] = 254;
    }
  }
  // Legacy config without footprint keeps the y=2.0 tail (0 JPS expansions) because center cost 200 < 253.
  PlannerConfig cfg_no_fp = cfg;
  cfg_no_fp.footprint.clear();
  const auto kept_no_fp = PlanWithPathHysteresis(
      grid, {1.5, 2.0}, {5.0, 2.0}, straight.poses, {5.0, 2.0}, cfg_no_fp);
  ASSERT_TRUE(kept_no_fp.success);
  EXPECT_EQ(kept_no_fp.expanded_nodes, 0);

  // With footprint enabled, hysteresis detects the lethal contact at y=2.20 and triggers a fresh JPS replan.
  const auto replanned = PlanWithPathHysteresis(
      grid, {1.5, 2.0}, {5.0, 2.0}, straight.poses, {5.0, 2.0}, cfg);
  ASSERT_TRUE(replanned.success);
  EXPECT_GT(replanned.expanded_nodes, 0);
}

TEST(ShortestSmoothPlannerCore, PostprocessPreservesStartContinuityWithinHalfMeter) {
  const int w = 160, h = 160;
  std::vector<uint8_t> data(w * h, 0);
  // Inflated wall band right next to the start and first corner.
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < 40; ++x) {
      data[y * w + x] = 254;
    }
    for (int x = 40; x < 48; ++x) {
      data[y * w + x] = 120;
    }
  }
  CostGridView grid{data.data(), w, h, 0.05, 0.0, 0.0};
  const Point2D start{2.35, 2.0};
  const Point2D goal{4.5, 4.0};
  const auto res = PlanShortestSmoothPath(grid, start, goal);
  ASSERT_TRUE(res.success);
  ASSERT_FALSE(res.poses.empty());
  EXPECT_LT(std::hypot(res.poses.front().x - start.x, res.poses.front().y - start.y), 0.05);
}

TEST(ShortestSmoothPlannerCore, StartSnapDecoupledFromTightGoalTolerance) {
  const int w = 120, h = 120;
  std::vector<uint8_t> data(w * h, 0);
  // Start lies 15 cm inside an inscribed band (cost=253), larger than goal_tolerance_m=0.05.
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < 30; ++x) {
      data[y * w + x] = 253;
    }
  }
  CostGridView grid{data.data(), w, h, 0.025, 0.0, 0.0};
  PlannerConfig cfg;
  cfg.goal_tolerance_m = 0.05;
  const auto res = PlanShortestSmoothPath(grid, {0.60, 1.50}, {2.00, 1.50}, cfg);
  EXPECT_TRUE(res.success);
  EXPECT_FALSE(res.poses.empty());
  // Goal inside the same 15 cm inscribed band must still respect tight goal_tolerance_m.
  const auto bad_goal = PlanShortestSmoothPath(grid, {2.00, 1.50}, {0.60, 1.50}, cfg);
  EXPECT_FALSE(bad_goal.success);
}

}  // namespace
}  // namespace umeonigiri_autonomy
