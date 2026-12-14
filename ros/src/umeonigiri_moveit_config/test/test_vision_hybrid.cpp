#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"
#include "umeonigiri_moveit_config/parallax_object_detector.hpp"
#include "umeonigiri_moveit_config/temporal_landmark_filter.hpp"
#include "umeonigiri_moveit_config/visual_landmark_detector.hpp"

namespace umeonigiri_grasp
{
namespace
{

cv::Mat make_classroom_floor(int width, int height, bool with_gradient = true)
{
  cv::Mat img(height, width, CV_8UC3);
  for (int y = 0; y < height; ++y) {
    cv::Vec3b * row = img.ptr<cv::Vec3b>(y);
    for (int x = 0; x < width; ++x) {
      const int grad = with_gradient ? ((x * 26) / width - 13 + (y * 16) / height - 8) : 0;
      const int v = std::clamp(145 + grad, 90, 210);
      row[x] = cv::Vec3b(
        static_cast<uchar>(v),
        static_cast<uchar>(v),
        static_cast<uchar>(v));
    }
  }
  return img;
}

TEST(VisionHybridTest, DetectsEqualLuminanceColoredCapAndRejectsCastShadow)
{
  // 640x360 classroom floor; place a 3cm-scale (~24px) blue bottle cap with near-identical
  // luminance to the floor (~145) plus a soft cast shadow (-20 luma).
  cv::Mat img = make_classroom_floor(640, 360, true);

  // Soft cast shadow on the left (darkened neutral gray, blurred edges).
  cv::Mat shadow_layer = img.clone();
  cv::ellipse(
    shadow_layer, cv::Point(180, 150), cv::Size(42, 26), 15.0, 0.0, 360.0,
    cv::Scalar(124, 124, 124), cv::FILLED);
  cv::GaussianBlur(shadow_layer, shadow_layer, cv::Size(21, 21), 7.0);
  shadow_layer(cv::Rect(110, 90, 150, 120)).copyTo(img(cv::Rect(110, 90, 150, 120)));

  // Colored bottle cap (BGR=(230, 130, 75) -> gray luma ~142, almost matching floor ~145).
  const double cap_cx = 412.0;
  const double cap_cy = 140.0;
  cv::circle(
    img, cv::Point(static_cast<int>(cap_cx), static_cast<int>(cap_cy)),
    13, cv::Scalar(230, 130, 75), cv::FILLED, cv::LINE_AA);

  VisualLandmarkDetector det;
  const auto lms = det.detect_structural_landmarks(img, 120.0, 0.25, 0.30);

  ASSERT_EQ(lms.size(), 1u) << "Expected exactly the colored cap (shadow must be rejected)";
  EXPECT_NEAR(lms[0].cx, cap_cx, 1.5);
  EXPECT_NEAR(lms[0].cy, cap_cy, 1.5);
  EXPECT_TRUE(lms[0].refined_subpixel);
}

TEST(VisionHybridTest, DetectsBrightAndDarkObjectsOnGradientFloor)
{
  cv::Mat img = make_classroom_floor(640, 360, true);

  // Bright crumpled paper scrap
  cv::circle(img, cv::Point(210, 120), 16, cv::Scalar(235, 235, 235), cv::FILLED, cv::LINE_AA);
  // Dark solid object with crisp edges
  cv::rectangle(img, cv::Rect(420, 100, 36, 28), cv::Scalar(35, 35, 35), cv::FILLED);

  VisualLandmarkDetector det;
  const auto lms = det.detect_structural_landmarks(img, 120.0, 0.25, 0.30);

  ASSERT_EQ(lms.size(), 2u);
  bool found_bright = false;
  bool found_dark = false;
  for (const auto & lm : lms) {
    if (std::hypot(lm.cx - 210.0, lm.cy - 120.0) < 1.5) {
      found_bright = true;
    }
    if (std::hypot(lm.cx - 437.5, lm.cy - 113.5) < 1.5) {
      found_dark = true;
    }
  }
  EXPECT_TRUE(found_bright);
  EXPECT_TRUE(found_dark);
}

TEST(VisionHybridTest, TemporalFilterSuppressesSingleFrameNoiseAndSmoothsJitter)
{
  TemporalFilterConfig cfg;
  cfg.confirm_frames = 2;
  cfg.max_missed = 2;
  cfg.match_radius_px = 30.0;
  cfg.ema_alpha = 0.40;
  cfg.jitter_radius_px = 6.0;
  TemporalLandmarkFilter filter(cfg);

  VisualLandmark noise;
  noise.label = "visual_object";
  noise.cx = 100.0;
  noise.cy = 100.0;
  noise.width = 24.0;
  noise.height = 24.0;
  noise.score = 0.7;

  VisualLandmark real_obj;
  real_obj.label = "visual_object";
  real_obj.cx = 320.0;
  real_obj.cy = 160.0;
  real_obj.width = 28.0;
  real_obj.height = 28.0;
  real_obj.score = 0.85;

  // Frame 1 (driving SEARCHING): neither single-frame noise nor unconfirmed object emits.
  auto out1 = filter.update({noise, real_obj}, /*require_confirmation=*/true);
  EXPECT_TRUE(out1.empty());

  // Frame 2 (driving SEARCHING): noise gone, real_obj persists with +2px jitter -> confirmed & damped.
  VisualLandmark real_obj_f2 = real_obj;
  real_obj_f2.cx += 2.0;
  auto out2 = filter.update({real_obj_f2}, /*require_confirmation=*/true);
  ASSERT_EQ(out2.size(), 1u);
  EXPECT_GT(out2[0].cx, 320.0);
  EXPECT_LT(out2[0].cx, 321.0) << "Sub-pixel jitter should be damped below half step";

  // VISUAL_ALIGN mode: brand-new object emits immediately with zero confirmation lag.
  VisualLandmark ibvs_obj = real_obj;
  ibvs_obj.cx = 500.0;
  ibvs_obj.cy = 180.0;
  auto out_ibvs = filter.update({ibvs_obj}, /*require_confirmation=*/false);
  ASSERT_EQ(out_ibvs.size(), 1u);
  EXPECT_NEAR(out_ibvs[0].cx, 500.0, 1e-6);
}

TEST(VisionHybridTest, ClosestToRobotProjectionOrdersNearObjectFirst)
{
  ArmGeometry geom{};
  geom.z0 = 0.1310;
  geom.l1 = 0.2860;
  geom.l2 = 0.2805;
  geom.l3 = 0.1172;
  EyeInHandMount mount{};
  mount.xyz_wrist = {-0.062, 0.0, 0.030};
  mount.rpy_wrist = {0.0, -kPi * 0.5, 0.0};
  const Joint4 pre_grasp{0.0, 0.98, 0.28, 1.88};
  const auto [cam_arm, r_arm_opt] = eye_in_hand_camera_pose(pre_grasp, geom, mount);
  const CameraIntrinsics intr{640, 360, 1.4338};
  const double floor_z = -0.206;

  // Two pixels along camera forward/backward axis: one closer to robot base, one farther.
  auto p_a = pixel_to_base_3d(320.0, 220.0, floor_z, cam_arm, r_arm_opt, intr, 0.05, 2.5);
  auto p_b = pixel_to_base_3d(320.0, 80.0, floor_z, cam_arm, r_arm_opt, intr, 0.05, 2.5);
  ASSERT_TRUE(p_a.has_value());
  ASSERT_TRUE(p_b.has_value());

  const double d_a = std::hypot((*p_a)[0] + 0.0419, (*p_a)[1]);
  const double d_b = std::hypot((*p_b)[0] + 0.0419, (*p_b)[1]);
  EXPECT_NE(std::round(d_a * 1000.0), std::round(d_b * 1000.0));
  EXPECT_LT(std::min(d_a, d_b), std::max(d_a, d_b));
}

TEST(VisionHybridTest, StructuralDetectionRunsUnder5MsPerFrameAt640x360)
{
  cv::Mat img = make_classroom_floor(640, 360, true);
  cv::circle(img, cv::Point(200, 120), 14, cv::Scalar(230, 130, 75), cv::FILLED);
  cv::circle(img, cv::Point(360, 150), 18, cv::Scalar(240, 240, 240), cv::FILLED);
  cv::rectangle(img, cv::Rect(480, 90, 32, 26), cv::Scalar(30, 30, 30), cv::FILLED);

  VisualLandmarkDetector det;
  // Warmup
  (void)det.detect_structural_landmarks(img, 120.0, 0.25, 0.30);

  constexpr int kIters = 30;
  const auto t0 = std::chrono::steady_clock::now();
  size_t total_found = 0;
  for (int i = 0; i < kIters; ++i) {
    total_found += det.detect_structural_landmarks(img, 120.0, 0.25, 0.30).size();
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double avg_ms =
    std::chrono::duration<double, std::milli>(t1 - t0).count() / static_cast<double>(kIters);

  std::printf("[VisionHybridBench] 640x360 structural+Lab avg = %.3f ms/frame (%.1f Hz)\n",
    avg_ms, 1000.0 / std::max(1e-3, avg_ms));
  EXPECT_EQ(total_found, static_cast<size_t>(kIters * 3));
  EXPECT_LT(avg_ms, 5.0);
}

TEST(VisionHybridTest, OnlineFloorModelMedianMadResistsLargeOutliersAndRunsFast)
{
  cv::Mat img = make_classroom_floor(640, 360, true);
  // Cover ~30% of the frame with a bright high-chroma foreground obstacle.
  cv::rectangle(img, cv::Rect(0, 0, 240, 280), cv::Scalar(40, 60, 230), cv::FILLED);
  // Small target on clean floor.
  cv::circle(img, cv::Point(460, 180), 16, cv::Scalar(220, 110, 60), cv::FILLED);

  OnlineFloorModel model;
  ParallaxEvidence no_parallax;
  // Warmup (2 updates needed for ready())
  model.update(img, no_parallax, 0.20, 0.20);
  model.update(img, no_parallax, 0.20, 0.20);
  ASSERT_TRUE(model.ready());

  const double floor_dev = model.box_floor_deviation(img, 360.0, 200.0, 40.0, 40.0);
  const double obj_dev = model.box_floor_deviation(img, 460.0, 180.0, 32.0, 32.0);
  EXPECT_LT(floor_dev, 2.5);
  EXPECT_GT(obj_dev, 5.0);

  constexpr int kIters = 50;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kIters; ++i) {
    model.update(img, no_parallax, 0.20, 0.12);
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double avg_ms =
    std::chrono::duration<double, std::milli>(t1 - t0).count() / static_cast<double>(kIters);
  std::printf("[VisionHybridBench] OnlineFloorModel 640x360 avg = %.3f ms/update\n", avg_ms);
  EXPECT_LT(avg_ms, 1.5);
}

TEST(VisionHybridTest, TemporalFilterTracksVelocityAndPreservesCrossingTargets)
{
  TemporalFilterConfig cfg;
  cfg.confirm_frames = 2;
  cfg.max_missed = 2;
  cfg.match_radius_px = 45.0;
  cfg.ema_alpha = 0.45;
  cfg.jitter_radius_px = 6.0;
  TemporalLandmarkFilter filter(cfg);

  // Move two targets along crossing horizontal trajectories (+12 px/frame vs -12 px/frame).
  std::vector<VisualLandmark> out;
  for (int f = 0; f < 6; ++f) {
    VisualLandmark a;
    a.label = "visual_object";
    a.cx = 200.0 + 12.0 * f;
    a.cy = 150.0;
    a.width = 24.0;
    a.height = 24.0;
    a.score = 0.9;

    VisualLandmark b = a;
    b.cx = 260.0 - 12.0 * f;
    b.cy = 156.0;

    out = filter.update({a, b}, /*require_confirmation=*/true);
  }
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(filter.active_track_count(), 2u);
  // After 6 frames: true positions are a.cx = 260, b.cx = 200.
  EXPECT_NEAR(out[0].cx, 260.0, 12.0);
  EXPECT_NEAR(out[1].cx, 200.0, 12.0);
}

TEST(VisionHybridTest, ExtractGraspGeometryResistsBorderShadow)
{
  cv::Mat img = make_classroom_floor(640, 360, false);
  // Dark shadow band right next to the target (touches the ROI border).
  cv::rectangle(img, cv::Rect(320, 110, 45, 70), cv::Scalar(40, 40, 40), cv::FILLED);
  // Target centered at (300, 145): 28x16 px colored block.
  cv::rectangle(img, cv::Rect(286, 137, 28, 16), cv::Scalar(220, 110, 50), cv::FILLED);

  ArmGeometry geom{};
  geom.z0 = 0.1310;
  geom.l1 = 0.2860;
  geom.l2 = 0.2805;
  geom.l3 = 0.1172;
  EyeInHandMount mount{};
  mount.xyz_wrist = {-0.062, 0.0, 0.030};
  mount.rpy_wrist = {0.0, -kPi * 0.5, 0.0};
  const Joint4 pre_grasp{0.0, 0.98, 0.28, 1.88};
  const auto [cam_arm, r_arm_opt] = eye_in_hand_camera_pose(pre_grasp, geom, mount);
  const CameraIntrinsics intr{640, 360, 1.4338};

  const GraspGeometry g = extract_class_agnostic_grasp_geometry(
    img, 302.0, 147.0, 30.0, 20.0, cam_arm, r_arm_opt, -0.206, intr, 0.09);
  ASSERT_TRUE(g.valid);
  EXPECT_NEAR(g.cx, 300.0, 3.0);
  EXPECT_NEAR(g.cy, 145.0, 3.0);
}

TEST(VisionHybridTest, GuardsNon8uImagesBgraAndNonFiniteInputs)
{
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  VisualLandmarkDetector det;

  // Non-8U depth images must return empty without OpenCV assertions.
  const cv::Mat img16(120, 160, CV_16UC3, cv::Scalar(1000, 1000, 1000));
  const cv::Mat img32(120, 160, CV_32FC3, cv::Scalar(0.5F, 0.5F, 0.5F));
  EXPECT_TRUE(det.detect_structural_landmarks(img16).empty());
  EXPECT_TRUE(det.detect_structural_landmarks(img32).empty());
  EXPECT_FALSE(det.detect_overhead_center_landmark(img16).has_value());
  EXPECT_FALSE(det.refine_yolo_box(img16, "obj", "0", 0.9, 80.0, 60.0, 20.0,
        20.0).refined_subpixel);

  // 4-channel BGRA image must be handled safely.
  cv::Mat bgra(240, 320, CV_8UC4, cv::Scalar(150, 150, 150, 255));
  cv::circle(bgra, cv::Point(160, 120), 22, cv::Scalar(30, 30, 220, 255), cv::FILLED);
  const auto bgra_lms = det.detect_structural_landmarks(bgra, 100.0, 0.20, 0.30);
  EXPECT_FALSE(bgra_lms.empty());

  // 1x1 tiny image and NaN boxes must not crash border median or HUD rendering.
  const cv::Mat tiny(1, 1, CV_8UC3, cv::Scalar(100, 100, 100));
  EXPECT_FALSE(det.refine_yolo_box(tiny, "obj", "0", 0.9, 0.0, 0.0, 1.0, 1.0).refined_subpixel);
  const auto nan_ref = det.refine_yolo_box(bgra, "obj", "0", kNaN, kNaN, 100.0, 20.0, 20.0);
  EXPECT_FALSE(nan_ref.refined_subpixel);
  EXPECT_TRUE(std::isfinite(nan_ref.cx) && std::isfinite(nan_ref.score));

  cv::Mat hud_img(120, 160, CV_8UC3, cv::Scalar(80, 80, 80));
  VisualLandmark bad_lm;
  bad_lm.label = "bad";
  bad_lm.cx = kNaN;
  bad_lm.cy = 50.0;
  bad_lm.width = 20.0;
  bad_lm.height = 20.0;
  VisualLandmark offscreen_lm;
  offscreen_lm.label = "off";
  offscreen_lm.cx = -500.0;
  offscreen_lm.cy = 900.0;
  offscreen_lm.width = 40.0;
  offscreen_lm.height = 40.0;
  EXPECT_NO_THROW(det.draw_hud(hud_img, {bad_lm, offscreen_lm}, "TEST", "IDLE", "", 30.0, 0.1));

  // TemporalLandmarkFilter must sanitize NaN config and reject NaN detections without aliasing
  // newly spawned tracks in the same frame.
  TemporalFilterConfig bad_cfg;
  bad_cfg.match_radius_px = kNaN;
  bad_cfg.ema_alpha = kNaN;
  bad_cfg.jitter_radius_px = kNaN;
  TemporalLandmarkFilter filter(bad_cfg);
  EXPECT_TRUE(filter.update({bad_lm}, false).empty());
  VisualLandmark good_lm;
  good_lm.cx = 200.0;
  good_lm.cy = 150.0;
  good_lm.width = 40.0;
  good_lm.height = 40.0;
  good_lm.score = 0.9;
  const auto mixed_out = filter.update({bad_lm, good_lm}, false);
  ASSERT_EQ(mixed_out.size(), 1u);
  EXPECT_NEAR(mixed_out[0].cx, 200.0, 1e-6);
  EXPECT_NEAR(mixed_out[0].cy, 150.0, 1e-6);

  // Parallax & OnlineFloorModel must guard wrong Mat types and non-finite inputs.
  const cv::Mat gray(120, 160, CV_8UC1, cv::Scalar(120));
  const cv::Mat h32 = cv::Mat::eye(3, 3, CV_32F);
  const auto ev_gray = compute_parallax_evidence(gray, gray, h32, 0.05);
  EXPECT_FALSE(ev_gray.active);
  const cv::Mat bgr(120, 160, CV_8UC3, cv::Scalar(120, 120, 120));
  const auto ev_h32 = compute_parallax_evidence(bgr, bgr, h32, 0.05);
  EXPECT_TRUE(ev_h32.active);
  const Mat3 eye_rot{{Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}}};
  const CameraIntrinsics intr{640, 360, 1.4338};
  EXPECT_FALSE(triangulate_two_view_3d(
    kNaN, 180.0, Vec3{0.0, 0.0, 0.2}, eye_rot,
    320.0, 180.0, Vec3{0.1, 0.0, 0.2}, eye_rot,
    -0.2, intr).has_value());

  OnlineFloorModel floor_model;
  ParallaxEvidence no_parallax;
  floor_model.update(gray, no_parallax, 0.2, 0.2);
  EXPECT_FALSE(floor_model.ready());
  EXPECT_DOUBLE_EQ(floor_model.box_floor_deviation(bgr, kNaN, 50.0, 20.0, 20.0), 0.0);
}

}  // namespace
}  // namespace umeonigiri_grasp
