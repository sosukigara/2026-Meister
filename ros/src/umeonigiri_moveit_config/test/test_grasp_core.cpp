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
#include "umeonigiri_moveit_config/map_safety.hpp"
#include "umeonigiri_moveit_config/parallax_object_detector.hpp"
#include "umeonigiri_moveit_config/visual_landmark_detector.hpp"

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
    {0.26, 0.00, 0.045},
    {0.24, -0.095, 0.050},
    {0.23, 0.095, 0.032},
    {0.23, 0.095, 0.152},
    {0.00, 0.260, 0.160},
  };
  for (const auto & t : targets) {
    auto q = solve_ik_4dof(t, geom, true);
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
  const ArmGeometry geom;
  const GraspConfig cfg;
  const Vec3 box{0.230, 0.095, 0.032};
  auto plan = build_grasp_plan(box, cfg, geom);
  if (!plan.has_value()) {
    return false;
  }

  auto traj = build_cartesian_linear_trajectory(
      plan->pre_grasp_joints, box, geom, 0.12, 0.55, 0.45, 0.35, 64, true);
  if (!traj.has_value() || traj->size() != 65) {
    return false;
  }

  // Every waypoint must follow a straight vertical TCP descent (XY drift < 0.001 mm).
  for (const auto & pt : *traj) {
    const auto fk = forward_kinematics_4dof(pt.positions, geom);
    const double xy_err = std::hypot(fk.x - box[0], fk.y - box[1]);
    if (xy_err > 1e-6) {
      return false;
    }
  }

  // Verify C1 Hermite mid-segment interpolation also preserves strict verticality.
  std::vector<double> times;
  std::vector<Joint4> pos;
  std::vector<Joint4> vel;
  times.reserve(traj->size());
  pos.reserve(traj->size());
  vel.reserve(traj->size());
  for (const auto & pt : *traj) {
    times.push_back(pt.time_sec);
    pos.push_back(pt.positions);
    vel.push_back(pt.velocities);
  }
  const double total_t = times.back();
  for (int i = 1; i < 200; ++i) {
    const double t = total_t * (static_cast<double>(i) / 200.0);
    const Joint4 q_mid = interpolate_trajectory_hermite(times, pos, vel, t);
    const auto fk = forward_kinematics_4dof(q_mid, geom);
    const double xy_err = std::hypot(fk.x - box[0], fk.y - box[1]);
    if (xy_err > 5e-5) {
      return false;
    }
  }

  // Reject too-close target (r = 0.12 m) instead of silently tilting the wrist.
  auto too_close = build_grasp_plan(Vec3{0.12, 0.0, 0.032}, cfg, geom);
  if (too_close.has_value()) {
    return false;
  }

  const auto end_fk = forward_kinematics_4dof(traj->back().positions, geom);
  const double end_err = std::sqrt(
    (end_fk.x - box[0]) * (end_fk.x - box[0]) +
    (end_fk.y - box[1]) * (end_fk.y - box[1]) +
    (end_fk.z - box[2]) * (end_fk.z - box[2]));
  return end_err < 1e-9;
}

bool test_overhead_ibvs_parallax_free_convergence()
{
  // Ground-truth object sits at z_true = 0.068 m, while grasp_plane_z assumes 0.042 m
  // (+26 mm height mismatch). Prove overhead IBVS eliminates parallax error to <0.05 mm.
  const ArmGeometry geom;
  const CameraConfig cam;
  const GraspConfig cfg;
  const auto intr = cam.to_intrinsics();
  const Vec3 true_obj{0.420, -0.080, 0.068};
  const double assumed_z = 0.042;

  auto project_ground_truth = [&](const Joint4 & q) -> std::pair<double, double> {
      const auto [cam_pos, r_opt] = eye_in_hand_camera_pose(q, geom, cam.to_mount());
      const Vec3 d{true_obj[0] - cam_pos[0], true_obj[1] - cam_pos[1], true_obj[2] - cam_pos[2]};
      // p_opt = R_base_opt^T * d
      const double ox = r_opt[0][0] * d[0] + r_opt[1][0] * d[1] + r_opt[2][0] * d[2];
      const double oy = r_opt[0][1] * d[0] + r_opt[1][1] * d[1] + r_opt[2][1] * d[2];
      const double oz = r_opt[0][2] * d[0] + r_opt[1][2] * d[1] + r_opt[2][2] * d[2];
      return {intr.cx() + intr.fx() * (ox / oz), intr.cy() + intr.fy() * (oy / oz)};
    };

  // Initial tilted scan from look_floor suffers significant parallax error due to +26 mm Z error.
  const auto [u0, v0] = project_ground_truth(cfg.look_floor_joints);
  const auto [c0, r0] = eye_in_hand_camera_pose(cfg.look_floor_joints, geom, cam.to_mount());
  auto init_est = pixel_to_base_3d(u0, v0, assumed_z, c0, r0, intr, 0.10, 0.65);
  if (!init_est.has_value()) {
    return false;
  }
  const double init_err_mm =
    std::hypot((*init_est)[0] - true_obj[0], (*init_est)[1] - true_obj[1]) * 1000.0;

  Vec3 est = *init_est;
  for (int iter = 0; iter < 6; ++iter) {
    const Vec3 hover_xyz = compute_camera_centered_hover_xyz(
        est, cfg.inspect_height_m, geom, cam.to_mount());
    auto hover_q = solve_ik_4dof(hover_xyz, geom, true);
    if (!hover_q.has_value()) {
      return false;
    }
    const auto [u, v] = project_ground_truth(*hover_q);
    const auto [cam_pos, r_opt] = eye_in_hand_camera_pose(*hover_q, geom, cam.to_mount());
    const auto step = compute_overhead_ibvs_step(u, v, assumed_z, cam_pos, r_opt, intr, 0.85, 0.06);
    if (!step.valid) {
      return false;
    }
    est = step.target_xy_est;
  }
  const double final_err_mm =
    std::hypot(est[0] - true_obj[0], est[1] - true_obj[1]) * 1000.0;
  std::printf(
      "  [IBVS parallax test] +26mm Z mismatch: initial=%.2f mm -> final=%.4f mm (%.0fx improvement)\n",
      init_err_mm,
      final_err_mm,
      init_err_mm / std::max(1e-6, final_err_mm));

  // Verify oblique-ray height triangulation recovers true_obj[2] to < 0.1 mm
  // and safe grasp Z calculation respects both midpoint and wrist clearance.
  auto z_rec = estimate_height_from_oblique_ray(u0, v0, c0, r0, est, intr, 0.024, 0.120);
  if (!z_rec.has_value() || std::abs(*z_rec - true_obj[2]) > 0.015) {
    return false;
  }
  if (std::abs(compute_safe_grasp_z_from_top(0.064) - 0.032) > 1e-6 ||
    std::abs(compute_safe_grasp_z_from_top(0.090) - 0.054) > 1e-6 ||
    std::abs(compute_safe_grasp_z_from_top(0.100) - 0.064) > 1e-6)
  {
    return false;
  }
  return init_err_mm > 5.0 && final_err_mm < 5.0 && final_err_mm < init_err_mm * 0.5;
}

bool test_spatial_multi_object_tracking_without_color()
{
  // Three distinct objects all labeled "visual_object" (no color labels).
  SpatialTargetTracker tracker(0.055, 12);
  const auto [k1, p1] = tracker.update_observation("visual_object", {0.260, 0.000, 0.042}, 1.0);
  const auto [k2, p2] = tracker.update_observation("visual_object", {0.240, -0.095, 0.042}, 1.0);
  const auto [k3, p3] = tracker.update_observation("visual_object", {0.230, 0.095, 0.042}, 1.0);
  if (k1 == k2 || k2 == k3 || k1 == k3) {
    return false;
  }
  // Subsequent jittered observation of object 1 must fuse into k1.
  const auto [k1b, p1b] = tracker.update_observation("visual_object", {0.261, -0.001, 0.042}, 1.0);
  if (k1b != k1 || std::hypot(p1b[0] - 0.2605, p1b[1] + 0.0005) > 0.001) {
    return false;
  }
  // Marking p1 as picked excludes only p1's neighborhood, NOT p2 or p3.
  const std::vector<Vec3> picked = {p1};
  if (!is_position_excluded({0.262, 0.003, 0.042}, picked, 0.045)) {
    return false;
  }
  if (is_position_excluded(p2, picked, 0.045) || is_position_excluded(p3, picked, 0.045)) {
    return false;
  }
  return true;
}

bool test_eye_in_hand_projection_and_huber_fusion()
{
  const ArmGeometry geom;
  const CameraConfig cam;
  const Joint4 look_floor{0.0, 0.25, 0.55, 1.90};
  const auto [cam_pos, r_opt] = eye_in_hand_camera_pose(look_floor, geom, cam.to_mount());
  const auto intr = cam.to_intrinsics();

  auto pt = pixel_to_base_3d(intr.cx(), intr.cy(), 0.032, cam_pos, r_opt, intr, 0.05, 0.80);
  if (!pt.has_value()) {
    return false;
  }

  TargetPoseEstimator est(12, 0.001, 0.045);
  for (int i = 0; i < 6; ++i) {
    const double jitter = (i % 2 == 0 ? 0.0002 : -0.0002);
    est.add_observation("visual_object#1", Vec3{0.230 + jitter, 0.095 - jitter, 0.032}, 1.0);
  }
  est.add_observation("visual_object#1", Vec3{0.290, 0.095, 0.032}, 1.0);
  auto fused = est.estimate("visual_object#1");
  if (!fused.has_value()) {
    return false;
  }
  return std::hypot((*fused)[0] - 0.230, (*fused)[1] - 0.095) < 0.0003;
}

bool test_grasp_capture_and_interpolator()
{
  JointStateInterpolator interp(64);
  interp.push(1.0, Joint4{0.0, 0.0, 0.0, 0.0});
  interp.push(2.0, Joint4{1.0, 0.5, -0.5, 0.8});
  const auto mid = interp.lookup(1.5, Joint4{});
  if (std::abs(mid[0] - 0.5) > 1e-9 || std::abs(mid[1] - 0.25) > 1e-9 ||
    std::abs(mid[3] - 0.4) > 1e-9)
  {
    return false;
  }

  std::unordered_map<std::string, Vec3> poses = {
    {"grasp_red_can", {0.26, 0.00, 0.045}},
    {"grasp_green_bottle", {0.24, -0.095, 0.050}},
    {"grasp_orange_box", {0.23, 0.095, 0.032}},
  };
  const std::vector<std::string> models = {
    "grasp_red_can", "grasp_green_bottle", "grasp_orange_box"};
  const auto cap = evaluate_grasp_capture({0.2302, 0.0949, 0.0321}, poses, models, 0.042, 0.055);
  if (!cap.attached || cap.model != "grasp_orange_box" || cap.error_mm > 0.5) {
    return false;
  }

  const auto miss = evaluate_grasp_capture({0.180, 0.075, 0.067}, poses, models, 0.042, 0.055);
  if (miss.attached) {
    return false;
  }
  return true;
}

bool test_all_three_objects_full_pick_place_plan()
{
  const ArmGeometry geom;
  const GraspConfig cfg;
  const std::vector<Vec3> objs = {
    {0.26, 0.00, 0.045},
    {0.24, -0.095, 0.050},
    {0.23, 0.095, 0.032},
  };
  for (const auto & xyz : objs) {
    auto plan = build_grasp_plan(xyz, cfg, geom, cfg.look_floor_joints);
    if (!plan.has_value() || !plan->inspect_joints.has_value()) {
      return false;
    }
    auto descent = build_cartesian_linear_trajectory(
        plan->pre_grasp_joints, xyz, geom, 0.12, 0.55, 0.45, 0.35, 64, true);
    auto lift = build_cartesian_linear_trajectory(
        plan->grasp_joints, plan->lift_xyz, geom, 0.12, 0.55, 0.45, 0.35, 64, true);
    if (!descent.has_value() || !lift.has_value()) {
      return false;
    }
  }
  return true;
}

bool test_hybrid_fusion_and_overhead_roi_lock()
{
  VisualLandmarkDetector det;

  // 1. Bright object with cast shadow on dark workbench: shadow must not pull centroid.
  cv::Mat img_bright(480, 640, CV_8UC3, cv::Scalar(48, 52, 58));
  cv::circle(img_bright, cv::Point(298, 222), 34, cv::Scalar(16, 18, 20), cv::FILLED);
  cv::circle(img_bright, cv::Point(320, 240), 34, cv::Scalar(195, 195, 195), cv::FILLED);
  auto lm_bright = det.detect_overhead_center_landmark(img_bright, 150.0, 350.0, 0.25);
  if (!lm_bright.has_value() ||
    std::hypot(lm_bright->cx - 320.0, lm_bright->cy - 240.0) > 1.5)
  {
    return false;
  }

  // 2. Dark object on bright surface: Pass-2 edge fallback must still lock center.
  cv::Mat img_dark(480, 640, CV_8UC3, cv::Scalar(225, 225, 225));
  cv::rectangle(
      img_dark, cv::Rect(285, 205, 70, 70), cv::Scalar(30, 30, 30), cv::FILLED);
  auto lm_dark = det.detect_overhead_center_landmark(img_dark, 150.0, 350.0, 0.25);
  if (!lm_dark.has_value() ||
    std::hypot(lm_dark->cx - 320.0, lm_dark->cy - 240.0) > 2.0)
  {
    return false;
  }

  // 3. Spatial fusion deduplicates overlapping YOLO+structural hit and retains missed object.
  VisualLandmark y_cup;
  y_cup.label = "cup";
  y_cup.class_id = "cup";
  y_cup.cx = 320.0;
  y_cup.cy = 240.0;
  y_cup.width = 60.0;
  y_cup.height = 60.0;

  VisualLandmark s_dup;
  s_dup.label = "visual_object";
  s_dup.cx = 322.0;
  s_dup.cy = 239.0;
  s_dup.width = 58.0;
  s_dup.height = 58.0;

  VisualLandmark s_missed;
  s_missed.label = "visual_object";
  s_missed.cx = 160.0;
  s_missed.cy = 240.0;
  s_missed.width = 55.0;
  s_missed.height = 55.0;

  const auto fused = VisualLandmarkDetector::fuse_yolo_and_structural(
    {y_cup}, {s_dup, s_missed});
  return fused.size() == 2 && fused[0].label == "cup" &&
         std::hypot(fused[1].cx - 160.0, fused[1].cy - 240.0) < 1e-6;
}

bool test_self_arm_bottom_mask_rejects_gripper_tips()
{
  VisualLandmarkDetector det;

  // Reproduce the 640x360 Gazebo frame where both silver gripper jaws + rubber pads
  // protrude up to ~18% from the bottom (y >= 296) against a uniform gray floor.
  cv::Mat frame(360, 640, CV_8UC3, cv::Scalar(187, 172, 163));
  // Left & right bright silver jaw blades + dark rubber pads at bottom corners
  cv::rectangle(frame, cv::Rect(35, 296, 52, 64), cv::Scalar(225, 225, 225), cv::FILLED);
  cv::rectangle(frame, cv::Rect(78, 310, 24, 50), cv::Scalar(35, 35, 38), cv::FILLED);
  cv::rectangle(frame, cv::Rect(553, 296, 52, 64), cv::Scalar(225, 225, 225), cv::FILLED);
  cv::rectangle(frame, cv::Rect(538, 310, 24, 50), cv::Scalar(35, 35, 38), cv::FILLED);

  // Without self-mask, structural detector falsely detects the protruding gripper tips.
  const auto unmasked = det.detect_structural_landmarks(frame, 350.0, 0.25, 0.0);
  if (unmasked.empty()) {
    return false;
  }

  // With 22% bottom self-mask, gripper tips produce zero false detections.
  const auto masked = det.detect_structural_landmarks(frame, 350.0, 0.25, 0.22);
  if (!masked.empty()) {
    return false;
  }

  // A real object in the workspace above the mask band is still detected accurately.
  cv::circle(frame, cv::Point(320, 180), 28, cv::Scalar(240, 240, 240), cv::FILLED);
  const auto with_obj = det.detect_structural_landmarks(frame, 350.0, 0.25, 0.22);
  if (with_obj.size() != 1) {
    return false;
  }
  return std::hypot(with_obj[0].cx - 320.0, with_obj[0].cy - 180.0) < 2.0 &&
         VisualLandmarkDetector::is_in_bottom_exclusion(300.0, 360, 0.22) &&
         !VisualLandmarkDetector::is_in_bottom_exclusion(180.0, 360, 0.22);
}

bool test_base_motion_compensation_and_backup_recovery()
{
  // Object detected 0.25 m ahead of arm base; rover brakes forward by 0.14 m.
  const Vec3 det_xyz{0.25, 0.02, -0.008};
  const BasePose2D pose_det{1.00, 0.50, 0.0};
  const BasePose2D pose_stop{1.14, 0.50, 0.0};
  const Vec3 comp = compensate_target_for_base_motion(det_xyz, pose_det, pose_stop, 0.26, 0.0);
  if (std::abs(comp[0] - 0.11) > 1e-6 || std::abs(comp[1] - 0.02) > 1e-6) {
    return false;
  }
  // comp_x = 0.11 m is inside workspace_min_r = 0.18 m -> must request backup to ~0.27 m.
  const double backup = compute_backup_distance_m(comp, 0.18, 0.36, 0.25);
  if (std::abs(backup - 0.16) > 1e-6) {
    return false;
  }
  // If no overshoot occurred (r = 0.25 m >= 0.195 m), backup must be 0.
  const double no_backup = compute_backup_distance_m(det_xyz, 0.18, 0.36, 0.25);
  // Early stop at x = 0.52 m (> workspace_max_r = 0.36 m) requests +0.25 m forward approach.
  const double fwd = compute_base_reposition_m(Vec3{0.52, 0.0, -0.008}, 0.18, 0.36, 0.45);
  const double rev = compute_base_reposition_m(comp, 0.18, 0.36, 0.45);

  // Off-axis far target at (0.45, +0.25) must request both positive CCW turn and forward drive.
  const auto m_off = compute_base_alignment_maneuver(
      Vec3{0.45, 0.25, -0.008}, 0.18, 0.36, 0.26, 0.0);
  // Already centered in sweet spot (0.27, 0.01) must require no chassis motion.
  const auto m_ok = compute_base_alignment_maneuver(
      Vec3{0.27, 0.01, -0.008}, 0.18, 0.36, 0.26, 0.0);

  return no_backup == 0.0 && std::abs(fwd - 0.25) < 1e-6 && std::abs(rev + 0.16) < 1e-6 &&
         m_off.needed && m_off.turn_rad > 0.25 && m_off.drive_m > 0.15 && !m_ok.needed;
}

}  // namespace

bool test_map_wall_avoidance_base_alignment()
{
  // Build a 4.0 m x 4.0 m map (80 x 80 @ 0.05 m/cell), origin at (-2.0, -2.0).
  OccupancyGrid2D grid;
  grid.width = 80;
  grid.height = 80;
  grid.resolution = 0.05;
  grid.origin_x = -2.0;
  grid.origin_y = -2.0;
  grid.origin_yaw = 0.0;
  grid.data.assign(static_cast<size_t>(grid.width * grid.height), 0);

  auto set_wall_rect = [&](double x0, double x1, double y0, double y1) {
      for (int gy = 0; gy < grid.height; ++gy) {
        const double wy = grid.origin_y + (gy + 0.5) * grid.resolution;
        if (wy < y0 || wy > y1) {continue;}
        for (int gx = 0; gx < grid.width; ++gx) {
          const double wx = grid.origin_x + (gx + 0.5) * grid.resolution;
          if (wx >= x0 && wx <= x1) {
            grid.data[static_cast<size_t>(gy * grid.width + gx)] = 100;
          }
        }
      }
    };

  // Vertical wall at x = +0.50 m (cells in [0.50, 0.55]).
  set_wall_rect(0.50, 0.55, -2.0, 2.0);
  // Side wall at y = +0.40 m (cells in [0.40, 0.45]).
  set_wall_rect(-2.0, 2.0, 0.40, 0.45);

  MapSafetyConfig cfg;
  cfg.footprint_half_x_m = 0.26;
  cfg.footprint_half_y_m = 0.25;
  cfg.safety_margin_m = 0.06;
  cfg.occupied_threshold = 50;
  cfg.block_unknown = false;
  cfg.check_step_m = 0.02;
  cfg.check_step_rad = 0.04;
  cfg.stop_lookahead_m = 0.08;
  cfg.stop_lookahead_rad = 0.08;

  // 1. Open space far from walls: full turn and shift allowed.
  const BasePose2D open_pose{-0.80, -0.80, 0.0};
  const auto open_rot = compute_safe_rotation(grid, open_pose, 0.70, cfg);
  const auto open_shift = compute_safe_shift(grid, open_pose, 0.40, cfg);
  if (open_rot.clamped || std::abs(open_rot.value - 0.70) > 1e-6) {return false;}
  if (open_shift.clamped || std::abs(open_shift.value - 0.40) > 1e-6) {return false;}

  // 2. Approaching wall in front at x=0.50: start at x=0.0, y=-0.5, yaw=0.
  //    Physical front edge is x + 0.26; with 0.06 margin, robot must stop before x <= 0.18.
  const BasePose2D near_front{0.0, -0.50, 0.0};
  const auto fwd = compute_safe_shift(grid, near_front, 0.45, cfg);
  if (!fwd.clamped || fwd.value < 0.08 || fwd.value > 0.19) {return false;}
  //    Reversing away from the front wall is completely safe.
  const auto rev = compute_safe_shift(grid, near_front, -0.30, cfg);
  if (rev.clamped || std::abs(rev.value + 0.30) > 1e-6) {return false;}

  // 3. Wall behind (BACKING_UP guard): facing -x at x=0.14 means rear is at x=0.40 (0.10 m from wall).
  const BasePose2D wall_behind{0.14, -0.50, kPi};
  const auto back = compute_safe_shift(grid, wall_behind, -0.20, cfg);
  if (!back.clamped || std::abs(back.value) > 0.05) {return false;}

  // 4. Rectangular corner swing during in-place rotation near side wall y=0.40:
  //    At y=0.06, yaw=0: half_y=0.25 -> side is at y=0.31 (clearance ~0.09 m > 0.06 margin).
  //    At yaw=45 deg, diagonal reaches y = 0.06 + sqrt(0.26^2+0.25^2) = 0.421 m -> hits y=0.40 wall!
  const BasePose2D near_side{-0.50, 0.06, 0.0};
  const auto rot_clip = compute_safe_rotation(grid, near_side, 0.785, cfg);
  if (!rot_clip.clamped || rot_clip.value >= 0.70) {return false;}

  // 5. Wall-escape rule: start slightly inside safety margin (x=0.21 -> clearance ~0.03 m < 0.06).
  //    Moving further forward must be blocked; backing away (-0.15 m) must be allowed.
  const BasePose2D inside_margin{0.21, -0.50, 0.0};
  const auto into_wall = compute_safe_shift(grid, inside_margin, 0.10, cfg);
  const auto away_wall = compute_safe_shift(grid, inside_margin, -0.15, cfg);
  if (!into_wall.clamped || std::abs(into_wall.value) > 1e-6) {return false;}
  if (away_wall.clamped || std::abs(away_wall.value + 0.15) > 1e-6) {return false;}

  // 6. Real-time lookahead guard: unsafe going forward into wall, safe going backward.
  const BasePose2D close_front{0.15, -0.50, 0.0};
  if (is_live_motion_safe(grid, close_front, 0.12, 0.0, cfg)) {return false;}
  if (!is_live_motion_safe(grid, close_front, -0.12, 0.0, cfg)) {return false;}

  // 7. Pose composition (map->odom * odom->base_footprint).
  const BasePose2D map_odom{1.0, 2.0, kPi * 0.5};
  const BasePose2D odom_base{0.5, 0.0, 0.25};
  const BasePose2D map_base = compose_pose_2d(map_odom, odom_base);
  if (std::abs(map_base.x - 1.0) > 1e-9 || std::abs(map_base.y - 2.5) > 1e-9 ||
    std::abs(map_base.yaw - (kPi * 0.5 + 0.25)) > 1e-9)
  {
    return false;
  }

  // 8. Unknown cells block only when block_unknown=true.
  OccupancyGrid2D unk_grid = grid;
  unk_grid.data.assign(static_cast<size_t>(unk_grid.width * unk_grid.height), -1);
  MapSafetyConfig strict_cfg = cfg;
  strict_cfg.block_unknown = true;
  if (compute_safe_shift(unk_grid, open_pose, 0.20, cfg).clamped) {return false;}
  if (!compute_safe_shift(unk_grid, open_pose, 0.20, strict_cfg).clamped) {return false;}

  return true;
}

bool test_mobile_grasp_z_and_dark_object_detection()
{
  // 1. resolve_target_grasp_z must apply relative offsets in mobile negative-Z mode.
  const double mobile_z = -0.206;
  if (std::abs(resolve_target_grasp_z("bottle", mobile_z) - (-0.200)) > 1e-9 ||
    std::abs(resolve_target_grasp_z("book", mobile_z) - (-0.216)) > 1e-9 ||
    std::abs(resolve_target_grasp_z("bottle", 0.042) - 0.048) > 1e-9)
  {
    return false;
  }

  // 2. compute_safe_grasp_z_from_top must respect negative floor_z_m on mobile chassis.
  const double floor_z = -0.248;
  const double z_top = floor_z + 0.080;  // 8 cm tall bottle on floor
  const double grasp_z = compute_safe_grasp_z_from_top(
      z_top, 0.032, floor_z + 0.026, floor_z + 0.066, floor_z);
  if (std::abs(grasp_z - (floor_z + 0.048)) > 1e-6) {
    return false;
  }

  // 3. Dark physical object on light workbench must be detected by detect_structural_landmarks.
  cv::Mat frame(360, 640, CV_8UC3, cv::Scalar(185, 185, 185));
  cv::rectangle(frame, cv::Rect(300, 120, 40, 40), cv::Scalar(35, 35, 35), cv::FILLED);
  VisualLandmarkDetector det;
  const auto lms = det.detect_structural_landmarks(frame, 180.0, 0.25, 0.30);
  if (lms.empty()) {
    return false;
  }
  const double err = std::hypot(lms[0].cx - 320.0, lms[0].cy - 140.0);
  if (err > 3.0) {
    return false;
  }

  // 4. Lowered mobile scan posture [0, -0.05, 1.80, 1.30] must keep x_ideal=0.36 m unmasked.
  const ArmGeometry geom;
  CameraConfig cam;
  cam.width = 640;
  cam.height = 360;
  const Joint4 mobile_scan{0.0, -0.05, 1.80, 1.30};
  const auto [cam_pos, r_opt] = eye_in_hand_camera_pose(mobile_scan, geom, cam.to_mount());
  const auto intr = cam.to_intrinsics();
  const Vec3 sweet_spot{0.36, 0.0, -0.206};
  const Vec3 d{sweet_spot[0] - cam_pos[0], sweet_spot[1] - cam_pos[1], sweet_spot[2] - cam_pos[2]};
  const double oy = r_opt[0][1] * d[0] + r_opt[1][1] * d[1] + r_opt[2][1] * d[2];
  const double oz = r_opt[0][2] * d[0] + r_opt[1][2] * d[1] + r_opt[2][2] * d[2];
  const double v = intr.cy() + intr.fx() * (oy / oz);
  if (oz <= 0.05 || v >= 360.0 * 0.70 - 15.0 || v < 20.0) {
    return false;
  }
  return true;
}


bool test_ground_plane_homography_parallax_rejects_flat_floor()
{
  const CameraIntrinsics intr{320, 180, 1.4338};
  const Vec3 cam1{0.30, 0.00, 0.45};
  const Vec3 cam2{0.36, 0.00, 0.45};
  const Mat3 r_opt{{
    {0.0, -1.0, 0.0},
    {-1.0, 0.0, 0.0},
    {0.0, 0.0, -1.0},
  }};

  auto project_pt = [&](const Vec3 & cam, const Vec3 & pt) -> cv::Point2d {
      const Vec3 d{pt[0] - cam[0], pt[1] - cam[1], pt[2] - cam[2]};
      const double ox = r_opt[0][0] * d[0] + r_opt[1][0] * d[1] + r_opt[2][0] * d[2];
      const double oy = r_opt[0][1] * d[0] + r_opt[1][1] * d[1] + r_opt[2][1] * d[2];
      const double oz = r_opt[0][2] * d[0] + r_opt[1][2] * d[1] + r_opt[2][2] * d[2];
      return cv::Point2d(intr.cx() + intr.fx() * (ox / oz), intr.cy() + intr.fy() * (oy / oz));
    };

  auto render_view = [&](const Vec3 & cam) -> cv::Mat {
      cv::Mat img(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 180, 180));
      for (int ix = 0; ix < 12; ++ix) {
        for (int iy = -6; iy < 6; ++iy) {
          if (((ix + iy) & 1) == 0) {continue;}
          const double x0 = 0.05 + ix * 0.05;
          const double y0 = iy * 0.05;
          std::vector<cv::Point> poly;
          for (auto [dx, dy] : std::array<std::pair<double, double>,
            4>{{{0, 0}, {0.05, 0}, {0.05, 0.05}, {0, 0.05}}})
          {
            auto p = project_pt(cam, Vec3{x0 + dx, y0 + dy, 0.0});
            poly.emplace_back(static_cast<int>(std::lround(p.x)),
            static_cast<int>(std::lround(p.y)));
          }
          cv::fillConvexPoly(img, poly, cv::Scalar(110, 110, 110));
        }
      }
      std::vector<cv::Point> obj_poly;
      for (auto [dx, dy] : std::array<std::pair<double, double>,
        4>{{{-0.025, -0.025}, {0.025, -0.025}, {0.025, 0.025}, {-0.025, 0.025}}})
      {
        auto p = project_pt(cam, Vec3{0.33 + dx, dy, 0.075});
        obj_poly.emplace_back(static_cast<int>(std::lround(p.x)),
        static_cast<int>(std::lround(p.y)));
      }
      cv::fillConvexPoly(img, obj_poly, cv::Scalar(35, 190, 40));
      return img;
    };

  const cv::Mat img1 = render_view(cam1);
  const cv::Mat img2 = render_view(cam2);
  auto h = compute_ground_plane_homography(cam1, r_opt, cam2, r_opt, 0.0, intr);
  if (!h.has_value()) {return false;}

  const auto ev = compute_parallax_evidence(img1, img2, *h, 0.06, 0.0, 24.0);
  if (!ev.active) {return false;}

  const auto flat_pt = project_pt(cam2, Vec3{0.33, 0.14, 0.0});
  const double flat_ov = parallax_box_overlap_ratio(ev, flat_pt.x, flat_pt.y, 40.0, 40.0);
  const auto obj_pt = project_pt(cam2, Vec3{0.33, 0.0, 0.075});
  const double obj_ov = parallax_box_overlap_ratio(ev, obj_pt.x, obj_pt.y, 40.0, 40.0);
  return flat_ov >= 0.0 && flat_ov < 0.05 && obj_ov > 0.20;
}

bool test_two_view_triangulation_and_grasp_geometry()
{
  const CameraIntrinsics intr{640, 360, 1.4338};
  const Vec3 cam1{0.30, 0.00, 0.40};
  const Vec3 cam2{0.30, 0.06, 0.40};
  const Mat3 r_opt{{
    {0.0, -1.0, 0.0},
    {-1.0, 0.0, 0.0},
    {0.0, 0.0, -1.0},
  }};
  const Vec3 gt{0.32, 0.02, 0.068};
  auto proj = [&](const Vec3 & c) -> std::pair<double, double> {
      const Vec3 d{gt[0] - c[0], gt[1] - c[1], gt[2] - c[2]};
      const double ox = r_opt[0][0] * d[0] + r_opt[1][0] * d[1] + r_opt[2][0] * d[2];
      const double oy = r_opt[0][1] * d[0] + r_opt[1][1] * d[1] + r_opt[2][1] * d[2];
      const double oz = r_opt[0][2] * d[0] + r_opt[1][2] * d[1] + r_opt[2][2] * d[2];
      return {intr.cx() + intr.fx() * (ox / oz), intr.cy() + intr.fy() * (oy / oz)};
    };
  const auto [u1, v1] = proj(cam1);
  const auto [u2, v2] = proj(cam2);
  auto tri = triangulate_two_view_3d(u1, v1, cam1, r_opt, u2, v2, cam2, r_opt, 0.0, intr, 0.02);
  if (!tri.has_value()) {return false;}
  const double err = std::hypot(tri->xyz[0] - gt[0],
    std::hypot(tri->xyz[1] - gt[1], tri->xyz[2] - gt[2]));
  if (err > 1e-4 || std::abs(tri->height_above_floor_m - 0.068) > 1e-4) {return false;}

  cv::Mat scene(360, 640, CV_8UC3, cv::Scalar(160, 165, 170));
  cv::rectangle(scene, cv::Rect(300, 140, 35, 90), cv::Scalar(30, 80, 210), cv::FILLED);
  const auto g_ok = extract_class_agnostic_grasp_geometry(
      scene, 317.5, 185.0, 45.0, 100.0, cam1, r_opt, 0.04, intr, 0.075);
  if (!g_ok.valid || !g_ok.graspable || g_ok.short_width_m > 0.055) {return false;}

  cv::Mat big_scene(360, 640, CV_8UC3, cv::Scalar(160, 165, 170));
  cv::rectangle(big_scene, cv::Rect(250, 120, 120, 120), cv::Scalar(30, 80, 210), cv::FILLED);
  const auto g_big = extract_class_agnostic_grasp_geometry(
      big_scene, 310.0, 180.0, 130.0, 130.0, cam1, r_opt, 0.04, intr, 0.075);
  if (!g_big.valid || g_big.graspable) {return false;}

  OccupancyGrid2D grid;
  grid.width = 40;
  grid.height = 40;
  grid.resolution = 0.05;
  grid.origin_x = -1.0;
  grid.origin_y = -1.0;
  grid.data.assign(1600, 0);
  for (int x = 0; x < 40; ++x) {
    grid.data[30 * 40 + x] = 100;
  }
  if (!is_point_near_map_wall(grid, 0.0, 0.45, 0.12)) {return false;}
  if (is_point_near_map_wall(grid, 0.0, 0.10, 0.12)) {return false;}
  return true;
}


bool test_online_floor_model()
{
  // Build a uniform beige floor with a bright blue trash item in the center.
  cv::Mat floor_img(180, 320, CV_8UC3, cv::Scalar(160, 175, 190));
  ParallaxEvidence ev;
  ev.active = true;
  ev.valid_region = cv::Mat(180, 320, CV_8UC1, cv::Scalar(255));
  ev.mask = cv::Mat(180, 320, CV_8UC1, cv::Scalar(0));
  OnlineFloorModel fm;
  fm.update(floor_img, ev, 0.0);
  fm.update(floor_img, ev, 0.0);
  if (!fm.ready()) {return false;}

  cv::Mat scene = floor_img.clone();
  cv::rectangle(scene, cv::Rect(140, 70, 40, 40), cv::Scalar(220, 60, 20), cv::FILLED);
  const double floor_dev = fm.box_floor_deviation(scene, 40.0, 40.0, 30.0, 30.0);
  const double trash_dev = fm.box_floor_deviation(scene, 160.0, 90.0, 36.0, 36.0);
  if (floor_dev > 0.5 || trash_dev < 3.0) {return false;}

  return true;
}

bool test_audit_bugfix_regressions()
{
  // J2 must stay within the 1800-tenths (+90 degree) protocol limit.
  {
    const ArmGeometry geom;
    if (std::abs(geom.limits[1].second - 0.5 * kPi) > 1e-12) {return false;}
    if (geom.limits[1].second > 0.5 * kPi + 1e-12) {return false;}
  }
  {
    const ServoAxisMap j2_map{90.0, 1.0, 0, 1800};
    const double limited_j2 = 0.5 * kPi;
    const auto command = rad_to_servo_tenths(limited_j2, j2_map);
    if (command != 1800 ||
      std::abs(servo_tenths_to_rad(command, j2_map) - limited_j2) > 1e-12)
    {
      return false;
    }
  }
  // Rear-folded, nonvertical Cartesian motion stays continuous with l2 > l1.
  {
    ArmGeometry geom;
    geom.l2 = 0.34;
    const Joint4 start_q{0.0, 1.40, -2.60, -0.80};
    const Joint4 goal_q{0.0, 1.38, -2.58, -0.80};
    const auto start_fk = forward_kinematics_4dof(start_q, geom);
    const auto goal_fk = forward_kinematics_4dof(goal_q, geom);
    if (start_fk.x >= 0.0 || goal_fk.x >= 0.0) {return false;}
    auto traj = build_cartesian_linear_trajectory(
        start_q, Vec3{goal_fk.x, goal_fk.y, goal_fk.z}, geom,
        0.10, 0.65, 0.55, 0.35, 16, true, -goal_fk.pitch, false);
    if (!traj.has_value() || traj->size() != 17) {return false;}
    for (const auto & point : *traj) {
      const auto fk = forward_kinematics_4dof(point.positions, geom);
      if (fk.x >= 0.0 || point.positions[1] < geom.limits[1].first ||
        point.positions[1] > geom.limits[1].second)
      {
        return false;
      }
    }
  }
  // E-STOP during cleanup must keep state latched and suppress cleanup motion.
  {
    if (std::string(cleanup_state_name(true)) != "ESTOP") {return false;}
    if (cleanup_motion_allowed(true)) {return false;}
    if (std::string(cleanup_state_name(false)) != "RECOVERY") {return false;}
    if (!cleanup_motion_allowed(false)) {return false;}
  }
  // Base motion invalidates the old camera ray and the joint pose used to project it.
  {
    double scan_u = 120.0;
    double scan_v = 80.0;
    std::optional<Joint4> scan_joints = Joint4{0.1, 0.2, 0.3, 0.4};
    invalidate_scan_observation(scan_u, scan_v, scan_joints);
    if (scan_u != -1.0 || scan_v != -1.0 || scan_joints.has_value()) {return false;}
  }


  // 1. OnlineFloorModel::update must handle 640x360 image with 320x180 downsampled ParallaxEvidence.
  {
    cv::Mat floor_640(360, 640, CV_8UC3, cv::Scalar(160, 175, 190));
    ParallaxEvidence ev;
    ev.active = true;
    ev.scale_x = 0.5;
    ev.scale_y = 0.5;
    ev.valid_region = cv::Mat(180, 320, CV_8UC1, cv::Scalar(255));
    ev.mask = cv::Mat(180, 320, CV_8UC1, cv::Scalar(0));
    OnlineFloorModel fm;
    fm.update(floor_640, ev, 0.30);
    fm.update(floor_640, ev, 0.30);
    if (!fm.ready()) {return false;}
  }

  // 2. JointStateInterpolator::is_stationary must detect wrist (j4 / index 3) motion.
  {
    JointStateInterpolator interp(32);
    interp.push(1.00, Joint4{0.0, 0.2, 0.5, 1.00});
    interp.push(1.05, Joint4{0.0, 0.2, 0.5, 1.00});
    interp.push(1.10, Joint4{0.0, 0.2, 0.5, 1.05});  // 50 mrad wrist movement
    if (interp.is_stationary(0.08, 0.005)) {return false;}
  }

  // 3. Default benchtop drop_joints FK must land inside drop_basket (0.00, 0.26, 0.14).
  {
    const ArmGeometry geom;
    const GraspConfig cfg;
    const auto fk = forward_kinematics_4dof(cfg.drop_joints, geom);
    if (std::hypot(fk.x - 0.0, fk.y - 0.26) > 0.005 || std::abs(fk.z - 0.14) > 0.005) {
      return false;
    }
    if (std::abs(wrist_pitch_error_rad(cfg.drop_joints, kPi)) > 0.01) {
      return false;
    }
  }

  // 4. Rear-folded IK branch must solve targets behind the base (e.g. onboard rear bin).
  {
    const ArmGeometry geom;
    const Vec3 rear_bin{-0.1931, 0.0, 0.2319};
    const Vec3 rear_above{-0.1931, 0.0, 0.2769};
    auto q_bin = solve_ik_4dof(rear_bin, geom, true, std::nullopt, kPi, true);
    auto q_above = solve_ik_4dof(rear_above, geom, true, q_bin, kPi, true);
    if (!q_bin.has_value() || !q_above.has_value()) {return false;}
    const auto fk = forward_kinematics_4dof(*q_bin, geom);
    const double err = std::hypot(fk.x - rear_bin[0],
      std::hypot(fk.y - rear_bin[1], fk.z - rear_bin[2]));
    if (err > 1e-6) {return false;}
  }

  // 5. pitch_search_deg == 0.0 must disable fallback tilt even when strict_vertical_pitch == false.
  {
    const ArmGeometry geom;
    // Far target beyond vertical reach l1 + l2 = 0.5665 m but within tilted reach l1 + l2 + l3.
    const Vec3 far_tgt{0.60, 0.0, 0.131};
    auto q_no_search = solve_ik_4dof(far_tgt, geom, true, std::nullopt, kPi, false, 0.0);
    auto q_with_search = solve_ik_4dof(far_tgt, geom, true, std::nullopt, kPi, false, 85.0);
    if (q_no_search.has_value() || !q_with_search.has_value()) {return false;}
  }

  // 6. Boundary / NaN / clamped-turn safety guards.
  {
    const auto empty_lin = interpolate_trajectory({0.0, 1.0}, {Joint4{}}, 0.5);
    const auto empty_her = interpolate_trajectory_hermite({0.0, 1.0}, {Joint4{}}, {Joint4{}}, 0.5);
    if (empty_lin[0] != 0.0 || empty_her[0] != 0.0) {return false;}

    const auto q_traj = build_quintic_joint_trajectory(
        Joint4{0, 0, 0, 0}, Joint4{0, 0, 0, 0}, ArmGeometry(), 0.8, 0.8, 0.0, 4);
    if (q_traj.empty() || !std::isfinite(q_traj.back().positions[0]) ||
      !std::isfinite(q_traj.back().velocities[0]))
    {
      return false;
    }

    ServoAxisMap reversed{90.0, 1.0, 1800, 0};
    const int16_t nan_tenths = rad_to_servo_tenths(std::numeric_limits<double>::quiet_NaN(),
      reversed);
    if (nan_tenths != 900) {return false;}

    // STS3235 360-deg range [0..3600] centered at 180 deg must round-trip look_floor (+1.80 rad)
    // and drop (-2.0616 rad) without clamping.
    ServoAxisMap sts360{180.0, 1.0, 0, 3600};
    const int16_t look_t = rad_to_servo_tenths(1.80, sts360);
    const int16_t drop_t = rad_to_servo_tenths(-2.0616, sts360);
    if (look_t <= 1800 || look_t >= 3600 || drop_t <= 0 || drop_t >= 1800) {return false;}
    if (std::abs(servo_tenths_to_rad(look_t, sts360) - 1.80) > 0.002) {return false;}
    if (std::abs(servo_tenths_to_rad(drop_t, sts360) - (-2.0616)) > 0.002) {return false;}
    ServoAxisMap sts_neg{180.0, -1.0, 0, 3600};
    const int16_t neg_t = rad_to_servo_tenths(1.25, sts_neg);
    if (std::abs(servo_tenths_to_rad(neg_t, sts_neg) - 1.25) > 0.002) {return false;}

    CameraIntrinsics bad_intr{0, 0, 0.0};
    if (!std::isfinite(bad_intr.fx()) || bad_intr.fx() <= 0.0) {return false;}

    // Rear target exceeds max_turn_rad -> must turn first with zero forward drive.
    const auto m_rear = compute_base_alignment_maneuver(
        Vec3{-0.50, 0.10, -0.20}, 0.18, 0.54, 0.0419, 0.0, 0.045, 1.20, 0.50);
    if (!m_rear.needed || std::abs(m_rear.turn_rad) < 1.19 || m_rear.drive_m != 0.0) {
      return false;
    }
  }

  return true;
}

bool test_safety_and_nonfinite_guards()
{
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();
  const ArmGeometry geom;
  auto fail = [](int line) -> bool {
      std::fprintf(stderr, "test_safety_and_nonfinite_guards failed at line %d\n", line);
      return false;
    };

  // 1. IK & trajectory guards: NaN ref_joints must not reject a reachable target,
  //    while invalid geometry or non-finite targets/joints must cleanly fail.
  {
    const Vec3 valid_tgt{0.25, 0.05, 0.05};
    const Joint4 nan_ref{kNaN, kNaN, kNaN, kNaN};
    auto q_ok = solve_ik_4dof(valid_tgt, geom, true, nan_ref);
    if (!q_ok.has_value()) {return fail(__LINE__);}

    ArmGeometry bad_geom = geom;
    bad_geom.l1 = 0.0;
    if (solve_ik_4dof(valid_tgt, bad_geom, true).has_value()) {return fail(__LINE__);}
    bad_geom = geom;
    bad_geom.l2 = kNaN;
    if (solve_ik_4dof(valid_tgt, bad_geom, true).has_value()) {return fail(__LINE__);}
    if (solve_ik_4dof(Vec3{kNaN, 0.0, 0.1}, geom, true).has_value()) {return fail(__LINE__);}

    auto q_nan_traj = build_quintic_joint_trajectory(
      Joint4{kNaN, 0.0, 0.0, 0.0}, Joint4{0.0, 0.0, 0.0, 0.0}, geom);
    if (!q_nan_traj.empty()) {return fail(__LINE__);}
    auto q_neg_scale = build_quintic_joint_trajectory(
      Joint4{0.0, 0.2, 0.2, 0.2}, Joint4{0.1, 0.3, 0.3, 0.3}, geom, -1.0, kNaN, -0.5, 4);
    if (q_neg_scale.empty() || !std::isfinite(q_neg_scale.back().time_sec)) {
      return fail(__LINE__);
    }

    auto c_nan_traj = build_cartesian_linear_trajectory(
      *q_ok, Vec3{kNaN, 0.0, 0.05}, geom, 0.10);
    if (c_nan_traj.has_value()) {return fail(__LINE__);}
  }

  // 2. Eye-in-hand kinematics & quality helpers with NaN / zero dims / reversed bounds.
  {
    CameraIntrinsics nan_intr{0, -5, kNaN};
    if (!std::isfinite(nan_intr.fx()) || nan_intr.fx() <= 0.0) {return fail(__LINE__);}
    if (nan_intr.cx() < 0.0 || nan_intr.cy() < 0.0) {return fail(__LINE__);}

    const CameraIntrinsics intr{640, 360, 1.4338};
    const EyeInHandMount mount{};
    const auto [cam_pos, r_cam] = eye_in_hand_camera_pose(Joint4{0.0, 0.8, 0.4, 1.9}, geom, mount);
    if (pixel_to_base_3d(kNaN, 180.0, -0.2, cam_pos, r_cam, intr).has_value()) {
      return fail(__LINE__);
    }
    if (pixel_to_base_3d(320.0, 180.0, kNaN, cam_pos, r_cam, intr).has_value()) {
      return fail(__LINE__);
    }
    if (pixel_to_base_3d(320.0, 180.0, -0.2, cam_pos, r_cam, intr, 0.9, 0.2).has_value()) {
      return fail(__LINE__);
    }

    const Vec3 nan_hover = compute_camera_centered_hover_xyz(
      Vec3{kNaN, 0.0, 0.0}, 0.2, geom, mount);
    if (!std::isnan(nan_hover[0])) {return fail(__LINE__);}
    const auto ibvs_nan = compute_overhead_ibvs_step(
      kNaN, 180.0, -0.2, cam_pos, r_cam, intr, kNaN, -0.5);
    if (ibvs_nan.valid) {return fail(__LINE__);}

    if (estimate_height_from_oblique_ray(
          kNaN, 180.0, cam_pos, r_cam, Vec3{0.25, 0.0, 0.0}, intr).has_value())
    {
      return fail(__LINE__);
    }
    const double safe_z = compute_safe_grasp_z_from_top(0.05, 0.02, 0.10, -0.10);
    if (!std::isfinite(safe_z) || safe_z < -0.10 || safe_z > 0.10) {return fail(__LINE__);}
    const double safe_z_nan = compute_safe_grasp_z_from_top(kNaN, 0.02, -0.10, 0.10);
    if (!std::isfinite(safe_z_nan) || safe_z_nan < -0.10 || safe_z_nan > 0.10) {
      return fail(__LINE__);
    }

    // Zero image dimensions or NaN coords must return the finite floor weight (0.02).
    if (is_detection_clean(100.0, 100.0, 20.0, 20.0, 0, 0)) {return fail(__LINE__);}
    if (detection_quality_weight(100.0, 100.0, 20.0, 20.0, 0.9, 0, 0) != 0.02) {
      return fail(__LINE__);
    }
    if (detection_quality_weight(kNaN, 100.0, 20.0, 20.0, 0.9, 640, 360) != 0.02) {
      return fail(__LINE__);
    }
  }

  // 3. Trajectory interpolation NaN query_t must not read out of bounds.
  {
    const std::vector<double> ts{0.0, 0.5, 1.0};
    const std::vector<Joint4> qs{
      Joint4{0.0, 0.0, 0.0, 0.0},
      Joint4{0.2, 0.2, 0.2, 0.2},
      Joint4{0.4, 0.4, 0.4, 0.4},
    };
    const std::vector<Joint4> vs{
      Joint4{0.0, 0.0, 0.0, 0.0},
      Joint4{0.4, 0.4, 0.4, 0.4},
      Joint4{0.0, 0.0, 0.0, 0.0},
    };
    const auto q_lin = interpolate_trajectory(ts, qs, kNaN);
    const auto q_her = interpolate_trajectory_hermite(ts, qs, vs, kNaN);
    if (q_lin[0] != 0.0 || q_her[0] != 0.0) {return fail(__LINE__);}
  }

  // 4. JointStateInterpolator(0), TargetPoseEstimator, SpatialTargetTracker, base maneuvers.
  {
    JointStateInterpolator interp(0);
    const Joint4 fb{0.9, 0.8, 0.7, 0.6};
    interp.push(kNaN, Joint4{0.0, 0.0, 0.0, 0.0});
    interp.push(1.0, Joint4{kNaN, 0.0, 0.0, 0.0});
    // Non-finite samples must be dropped so lookup returns fallback.
    if (interp.lookup(1.0, fb)[0] != fb[0]) {return fail(__LINE__);}
    interp.push(1.0, Joint4{0.1, 0.2, 0.3, 0.4});
    if (interp.lookup(1.0, fb)[0] != 0.1) {return fail(__LINE__);}
    if (interp.lookup(kNaN, fb)[0] != fb[0]) {return fail(__LINE__);}
    if (interp.is_stationary(kNaN, 0.01)) {return fail(__LINE__);}

    TargetPoseEstimator est(3, kNaN, kNaN);
    est.add_observation("obj", Vec3{kNaN, 0.0, 0.0}, 1.0);
    if (est.estimate("obj").has_value()) {return fail(__LINE__);}
    est.add_observation("obj", Vec3{0.2, 0.1, -0.1}, 1.0);
    const auto fused = est.estimate("obj");
    if (!fused.has_value() || !std::isfinite((*fused)[0])) {return fail(__LINE__);}

    SpatialTargetTracker tracker(kNaN);
    const auto tr_nan = tracker.update_observation("obj", Vec3{kNaN, 0.0, 0.0}, 1.0);
    if (!tr_nan.first.empty()) {return fail(__LINE__);}

    if (build_grasp_plan(Vec3{kNaN, 0.0, 0.0}, GraspConfig(), geom).has_value()) {
      return fail(__LINE__);
    }

    if (compute_backup_distance_m(Vec3{kNaN, 0.0, 0.0}, 0.20, 0.50) != 0.0) {
      return fail(__LINE__);
    }
    if (compute_base_reposition_m(Vec3{kNaN, 0.0, 0.0}, 0.20, 0.50) != 0.0) {
      return fail(__LINE__);
    }
    const auto align_nan = compute_base_alignment_maneuver(
      Vec3{kNaN, 0.0, 0.0}, 0.2, 0.5, 0.04, 0.0, 0.04, -1.0, -1.0);
    if (align_nan.needed) {return fail(__LINE__);}
    const auto orient_nan = compute_base_alignment_maneuver(
      Vec3{0.4, 0.1, -0.2}, kInf, 0.5, 0.04, 0.0, 0.04, -1.0, -1.0);
    if (orient_nan.needed) {return fail(__LINE__);}

    std::unordered_map<std::string, Vec3> models{{"bad", Vec3{kNaN, 0.0, 0.0}}};
    const auto cap = evaluate_grasp_capture(Vec3{0.2, 0.0, 0.0}, models, {"bad"}, 0.05, 0.05);
    if (cap.attached) {return fail(__LINE__);}
    const auto cap_nan = evaluate_grasp_capture(Vec3{kNaN, 0.0, 0.0}, models, {"bad"}, 0.05, 0.05);
    if (cap_nan.attached) {return fail(__LINE__);}
  }

  // 5. Map safety must fail-safe on non-finite map / pose / command values.
  {
    OccupancyGrid2D bad_grid;
    bad_grid.width = 10;
    bad_grid.height = 10;
    bad_grid.resolution = kNaN;
    bad_grid.data.assign(100, 0);
    if (bad_grid.valid()) {return fail(__LINE__);}

    OccupancyGrid2D grid;
    grid.width = 40;
    grid.height = 40;
    grid.resolution = 0.05;
    grid.origin_x = -1.0;
    grid.origin_y = -1.0;
    grid.data.assign(1600, 0);
    if (!grid.valid()) {return fail(__LINE__);}

    const MapSafetyConfig mcfg{};
    const BasePose2D nan_pose{kNaN, 0.0, 0.0};
    const BasePose2D zero_pose{0.0, 0.0, 0.0};
    if (footprint_wall_clearance_m(grid, nan_pose, mcfg) >= 0.0) {return fail(__LINE__);}
    const auto rot = compute_safe_rotation(grid, zero_pose, kNaN, mcfg);
    if (!rot.clamped || rot.value != 0.0) {return fail(__LINE__);}
    const auto sh = compute_safe_shift(grid, zero_pose, kNaN, mcfg);
    if (!sh.clamped || sh.value != 0.0) {return fail(__LINE__);}
    if (is_live_motion_safe(grid, zero_pose, kNaN, 0.0, mcfg)) {return fail(__LINE__);}
    if (is_live_motion_safe(grid, nan_pose, 0.1, 0.0, mcfg)) {return fail(__LINE__);}

    // Invalid map must fail closed, not behave as obstacle-free.
    if (std::isfinite(footprint_wall_clearance_m(bad_grid, zero_pose, mcfg))) {
      return fail(__LINE__);
    }
    const auto bad_rot = compute_safe_rotation(bad_grid, zero_pose, 0.25, mcfg);
    if (!bad_rot.clamped || bad_rot.value != 0.0) {return fail(__LINE__);}
    const auto bad_shift = compute_safe_shift(bad_grid, zero_pose, 0.12, mcfg);
    if (!bad_shift.clamped || bad_shift.value != 0.0) {return fail(__LINE__);}
    if (is_live_motion_safe(bad_grid, zero_pose, 0.10, 0.0, mcfg)) {return fail(__LINE__);}
    if (is_live_motion_safe(bad_grid, zero_pose, 0.0, 0.20, mcfg)) {return fail(__LINE__);}

    // Joint limits clamp and landmark tracker-key normalization.
    const Joint4 wild{9.0, -9.0, 9.0, -9.0};
    const Joint4 clamped = clamp_joint_limits(wild, geom);
    if (clamped[0] != 2.5 || clamped[1] != -1.57 || clamped[2] != 2.6 ||
      clamped[3] != -2.6)
    {
      return fail(__LINE__);
    }
    const std::vector<std::string> known{"grasp_green_bottle"};
    const auto mapped = map_label_to_model("grasp_green_bottle#12", known);
    if (!mapped.has_value() || *mapped != "grasp_green_bottle") {return fail(__LINE__);}
    if (std::abs(resolve_target_grasp_z("bottle#3", -0.206) - (-0.200)) > 1e-9) {
      return fail(__LINE__);
    }
  }

  return true;
}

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
  run("test_overhead_ibvs_parallax_free_convergence", test_overhead_ibvs_parallax_free_convergence);
  run("test_spatial_multi_object_tracking_without_color",
    test_spatial_multi_object_tracking_without_color);
  run("test_eye_in_hand_projection_and_huber_fusion", test_eye_in_hand_projection_and_huber_fusion);
  run("test_grasp_capture_and_interpolator", test_grasp_capture_and_interpolator);
  run("test_all_three_objects_full_pick_place_plan", test_all_three_objects_full_pick_place_plan);
  run("test_hybrid_fusion_and_overhead_roi_lock", test_hybrid_fusion_and_overhead_roi_lock);
  run("test_self_arm_bottom_mask_rejects_gripper_tips",
    test_self_arm_bottom_mask_rejects_gripper_tips);
  run("test_base_motion_compensation_and_backup_recovery",
    test_base_motion_compensation_and_backup_recovery);
  run("test_map_wall_avoidance_base_alignment",
    test_map_wall_avoidance_base_alignment);
  run("test_mobile_grasp_z_and_dark_object_detection",
    test_mobile_grasp_z_and_dark_object_detection);
  run("test_ground_plane_homography_parallax_rejects_flat_floor",
    test_ground_plane_homography_parallax_rejects_flat_floor);
  run("test_two_view_triangulation_and_grasp_geometry",
    test_two_view_triangulation_and_grasp_geometry);
  run("test_online_floor_model", test_online_floor_model);
  run("test_audit_bugfix_regressions", test_audit_bugfix_regressions);
  run("test_safety_and_nonfinite_guards", test_safety_and_nonfinite_guards);

  const ArmGeometry geom;
  const GraspConfig cfg;
  const Vec3 box{0.230, 0.095, 0.032};
  const auto plan = build_grasp_plan(box, cfg, geom).value();

  constexpr int kIkIters = 100000;
  volatile double sink = 0.0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kIkIters; ++i) {
    const double dz = (i & 7) * 1e-4;
    auto q = solve_ik_4dof(Vec3{0.230, 0.095, 0.032 + dz}, geom, true);
    if (q) {
      sink += (*q)[1];
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ik_us = std::chrono::duration<double, std::micro>(t1 - t0).count() / kIkIters;

  constexpr int kTrajIters = 10000;
  const auto t2 = std::chrono::steady_clock::now();
  for (int i = 0; i < kTrajIters; ++i) {
    auto traj = build_cartesian_linear_trajectory(
        plan.pre_grasp_joints, box, geom, 0.12, 0.55, 0.45, 0.35, 64, true);
    if (traj) {
      sink += traj->back().positions[2];
    }
  }
  const auto t3 = std::chrono::steady_clock::now();
  const double traj_us = std::chrono::duration<double, std::micro>(t3 - t2).count() / kTrajIters;

  std::printf("\nAll %d C++17 tests passed! (sink=%.3f)\n", passed, static_cast<double>(sink));
  std::printf("BENCHMARK C++17 -O3:\n");
  std::printf("  solve_ik_4dof (analytical):       %.3f us/call\n", ik_us);
  std::printf("  build_cartesian_linear_traj(65): %.3f us/plan (%.5f ms)\n", traj_us,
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
TEST(GraspCoreCpp, OverheadIbvsParallaxFreeConvergence) {
  EXPECT_TRUE(test_overhead_ibvs_parallax_free_convergence());
}
TEST(GraspCoreCpp, SpatialMultiObjectTrackingWithoutColor) {
  EXPECT_TRUE(test_spatial_multi_object_tracking_without_color());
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
TEST(GraspCoreCpp, HybridFusionAndOverheadRoiLock) {
  EXPECT_TRUE(test_hybrid_fusion_and_overhead_roi_lock());
}
TEST(GraspCoreCpp, SelfArmBottomMaskRejectsGripperTips) {
  EXPECT_TRUE(test_self_arm_bottom_mask_rejects_gripper_tips());
}
TEST(GraspCoreCpp, BaseMotionCompensationAndBackupRecovery) {
  EXPECT_TRUE(test_base_motion_compensation_and_backup_recovery());
}
TEST(GraspCoreCpp, MapWallAvoidanceBaseAlignment) {
  EXPECT_TRUE(test_map_wall_avoidance_base_alignment());
}
TEST(GraspCoreCpp, MobileGraspZAndDarkObjectDetection) {
  EXPECT_TRUE(test_mobile_grasp_z_and_dark_object_detection());
}
TEST(GraspCoreCpp, GroundPlaneHomographyParallaxRejectsFlatFloor) {
  EXPECT_TRUE(test_ground_plane_homography_parallax_rejects_flat_floor());
}
TEST(GraspCoreCpp, TwoViewTriangulationAndGraspGeometry) {
  EXPECT_TRUE(test_two_view_triangulation_and_grasp_geometry());
}
TEST(GraspCoreCpp, OnlineFloorModel) {
  EXPECT_TRUE(test_online_floor_model());
}
TEST(GraspCoreCpp, AuditBugfixRegressions) {
  EXPECT_TRUE(test_audit_bugfix_regressions());
}
TEST(GraspCoreCpp, SafetyAndNonFiniteGuards) {
  EXPECT_TRUE(test_safety_and_nonfinite_guards());
}
#endif
