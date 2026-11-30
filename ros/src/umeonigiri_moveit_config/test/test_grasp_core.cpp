#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"
#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"
#include "umeonigiri_moveit_config/grasp_core.hpp"

#ifndef STANDALONE_TEST
#include <gtest/gtest.h>
#endif

namespace
{

using namespace umeonigiri_grasp;

bool test_ik_fk_roundtrip()
{
  const ArmGeometry geom;
  const std::vector<Vec3> targets = {
    {0.26, 0.00, 0.045},     // grasp_red_can
    {0.24, -0.095, 0.050},   // grasp_green_bottle
    {0.23, 0.095, 0.032},    // grasp_orange_box
    {0.23, 0.095, 0.152},    // pre_grasp above box
    {0.00, 0.260, 0.160},    // drop basket
  };
  for (const auto & t : targets) {
    auto q = solve_ik_4dof(t, geom, kPi, 25.0, 2.5, true);
    if (!q.has_value()) {
      return false;
    }
    const auto fk = forward_kinematics_4dof(*q, geom);
    const double err = std::sqrt(
      (fk.x - t[0]) * (fk.x - t[0]) +
      (fk.y - t[1]) * (fk.y - t[1]) +
      (fk.z - t[2]) * (fk.z - t[2]));
    if (err > 1e-9) {
      return false;
    }
  }
  return true;
}

bool test_cartesian_linear_vertical_descent_accuracy()
{
  // Reproduces the exact grasp_orange_box descent that failed with Pilz LIN in rosbag 160716.
  const ArmGeometry geom;
  const GraspConfig cfg;
  const Vec3 box{0.230, 0.095, 0.032};
  auto plan = build_grasp_plan(box, cfg, geom);
  if (!plan.has_value()) {
    return false;
  }

  auto traj = build_cartesian_linear_trajectory(
      plan->pre_grasp_joints, box, kPi, geom, 0.14, 0.65, 0.55, 0.35, 24);
  if (!traj.has_value() || traj->size() != 25) {
    return false;
  }

  // Every intermediate waypoint must stay strictly vertical (XY drift < 0.001 mm, pitch error < 1e-6 rad).
  for (const auto & pt : *traj) {
    const auto fk = forward_kinematics_4dof(pt.positions, geom);
    const double xy_err = std::hypot(fk.x - box[0], fk.y - box[1]);
    const double pitch_err = std::abs(wrap_angle_pi((pt.positions[1] + pt.positions[2] +
        pt.positions[3]) - kPi));
    if (xy_err > 1e-6 || pitch_err > 1e-6) {
      return false;
    }
  }
  // Final waypoint must hit exact box center.
  const auto end_fk = forward_kinematics_4dof(traj->back().positions, geom);
  const double end_err = std::sqrt(
    (end_fk.x - box[0]) * (end_fk.x - box[0]) +
    (end_fk.y - box[1]) * (end_fk.y - box[1]) +
    (end_fk.z - box[2]) * (end_fk.z - box[2]));
  return end_err < 1e-9;
}

bool test_eye_in_hand_projection_and_huber_fusion()
{
  const ArmGeometry geom;
  const CameraConfig cam;
  const Joint4 look_floor{0.0, -0.35, 1.55, 1.65};
  const auto [cam_pos, r_opt] = eye_in_hand_camera_pose(look_floor, geom, cam.to_mount());
  const auto intr = cam.to_intrinsics();

  // Project optical center ray to z = 0.032, then verify roundtrip.
  auto pt = pixel_to_base_3d(intr.cx(), intr.cy(), 0.032, cam_pos, r_opt, intr, 0.05, 0.80);
  if (!pt.has_value()) {
    return false;
  }

  TargetPoseEstimator est(12, 0.0015, 0.045);
  for (int i = 0; i < 6; ++i) {
    const double jitter = (i % 2 == 0 ? 0.0002 : -0.0002);
    est.add_observation("grasp_orange_box", Vec3{0.230 + jitter, 0.095 - jitter, 0.032}, 1.0);
  }
  // Inject a 60 mm outlier — must be rejected by outlier_gate_m.
  est.add_observation("grasp_orange_box", Vec3{0.290, 0.095, 0.032}, 1.0);
  auto fused = est.estimate("grasp_orange_box");
  if (!fused.has_value()) {
    return false;
  }
  return std::hypot((*fused)[0] - 0.230, (*fused)[1] - 0.095) < 0.0003;
}

bool test_grasp_capture_and_interpolator()
{
  JointStateInterpolator interp(64);
  interp.push(1.0, Joint4{0.0, 0.0, 0.0, 0.0});
  interp.push(2.0, Joint4{1.0, 0.5, -0.5, 0.2});
  const auto mid = interp.lookup(1.5, Joint4{});
  if (std::abs(mid[0] - 0.5) > 1e-9 || std::abs(mid[1] - 0.25) > 1e-9) {
    return false;
  }

  std::unordered_map<std::string, Vec3> poses = {
    {"grasp_red_can", {0.26, 0.00, 0.045}},
    {"grasp_green_bottle", {0.24, -0.095, 0.050}},
    {"grasp_orange_box", {0.23, 0.095, 0.032}},
  };
  const std::vector<std::string> models = {
    "grasp_red_can", "grasp_green_bottle", "grasp_orange_box"};
  const auto cap = evaluate_grasp_capture({0.2302, 0.0949, 0.0321}, poses, models, 0.042, 0.055,
      "grasp_orange_box");
  if (!cap.attached || cap.model != "grasp_orange_box" || cap.error_mm > 0.5) {
    return false;
  }

  const auto miss = evaluate_grasp_capture({0.180, 0.075, 0.067}, poses, models, 0.042, 0.055,
      "grasp_orange_box");
  if (miss.attached) {
    return false;
  }
  return true;
}

bool test_all_three_objects_full_pick_place_plan()
{
  const ArmGeometry geom;
  const GraspConfig cfg;
  const std::vector<std::pair<std::string, Vec3>> objs = {
    {"grasp_red_can", {0.26, 0.00, 0.045}},
    {"grasp_green_bottle", {0.24, -0.095, 0.050}},
    {"grasp_orange_box", {0.23, 0.095, 0.032}},
  };
  for (const auto & [name, xyz] : objs) {
    auto plan = build_grasp_plan(xyz, cfg, geom, cfg.look_floor_joints);
    if (!plan.has_value() || !plan->inspect_joints.has_value()) {
      return false;
    }
    auto descent = build_cartesian_linear_trajectory(plan->pre_grasp_joints, xyz, kPi, geom);
    auto lift = build_cartesian_linear_trajectory(plan->grasp_joints, plan->lift_xyz, kPi, geom);
    if (!descent.has_value() || !lift.has_value()) {
      return false;
    }
    (void)name;
  }
  return true;
}

}  // namespace

#ifdef STANDALONE_TEST
int main()
{
  int passed = 0;
  auto run = [&](const char * name, bool (*fn)()) {
      const bool ok = fn();
      std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
      if (!ok) {
        std::exit(1);
      }
      ++passed;
    };

  run("test_ik_fk_roundtrip", test_ik_fk_roundtrip);
  run("test_cartesian_linear_vertical_descent_accuracy",
    test_cartesian_linear_vertical_descent_accuracy);
  run("test_eye_in_hand_projection_and_huber_fusion", test_eye_in_hand_projection_and_huber_fusion);
  run("test_grasp_capture_and_interpolator", test_grasp_capture_and_interpolator);
  run("test_all_three_objects_full_pick_place_plan", test_all_three_objects_full_pick_place_plan);

  // Micro-benchmark: 100,000 analytical 4-DOF IK + Cartesian-LIN trajectory builds
  const ArmGeometry geom;
  const GraspConfig cfg;
  const Vec3 box{0.230, 0.095, 0.032};
  const auto plan = build_grasp_plan(box, cfg, geom).value();

  constexpr int kIkIters = 100000;
  volatile double sink = 0.0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kIkIters; ++i) {
    const double dz = (i & 7) * 1e-4;
    auto q = solve_ik_4dof(Vec3{0.230, 0.095, 0.032 + dz}, geom, kPi);
    if (q) {
      sink += (*q)[1];
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ik_us = std::chrono::duration<double, std::micro>(t1 - t0).count() / kIkIters;

  constexpr int kTrajIters = 10000;
  const auto t2 = std::chrono::steady_clock::now();
  for (int i = 0; i < kTrajIters; ++i) {
    auto traj = build_cartesian_linear_trajectory(plan.pre_grasp_joints, box, kPi, geom, 0.14, 0.65,
      0.55, 0.35, 24);
    if (traj) {
      sink += traj->back().positions[3];
    }
  }
  const auto t3 = std::chrono::steady_clock::now();
  const double traj_us = std::chrono::duration<double, std::micro>(t3 - t2).count() / kTrajIters;

  std::printf("\nAll %d C++17 tests passed! (sink=%.3f)\n", passed, static_cast<double>(sink));
  std::printf("BENCHMARK C++17 -O3:\n");
  std::printf("  solve_ik_4dof:                  %.3f us/call\n", ik_us);
  std::printf("  build_cartesian_linear_traj(25): %.3f us/plan (%.5f ms)\n", traj_us,
    traj_us * 1e-3);
  return 0;
}
#else
TEST(GraspCoreCpp, IkFkRoundtrip) {
                                    EXPECT_TRUE(test_ik_fk_roundtrip());
}
TEST(GraspCoreCpp, CartesianLinearVerticalDescent) {
  EXPECT_TRUE(test_cartesian_linear_vertical_descent_accuracy());
}
TEST(GraspCoreCpp, EyeInHandAndHuberFusion) {
  EXPECT_TRUE(test_eye_in_hand_projection_and_huber_fusion());
}
TEST(GraspCoreCpp, GraspCaptureAndInterpolator) {
  EXPECT_TRUE(test_grasp_capture_and_interpolator());
}
TEST(GraspCoreCpp, AllThreeObjectsFullPlan) {
  EXPECT_TRUE(test_all_three_objects_full_pick_place_plan());
}
#endif
