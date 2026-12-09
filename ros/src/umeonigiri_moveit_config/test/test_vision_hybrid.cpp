#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"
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

}  // namespace
}  // namespace umeonigiri_grasp
