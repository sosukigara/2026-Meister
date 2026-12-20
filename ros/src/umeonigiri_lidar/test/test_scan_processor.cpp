#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "umeonigiri_lidar/scan_processor.hpp"

namespace umeonigiri_lidar {
namespace {

TEST(ScanProcessorTest, DeskewIgnoresBelowThresholdAndScalesToScanEnd) {
  EXPECT_DOUBLE_EQ(ComputeDeskewAngleOffsetDeg(0.0, 0.1, 0.02, 0.05), 0.0);
  EXPECT_DOUBLE_EQ(ComputeDeskewAngleOffsetDeg(1.0, 0.1, 0.5, 0.05), 0.0);
  const double deg = ComputeDeskewAngleOffsetDeg(0.0, 0.1, 0.5, 0.05);
  EXPECT_NEAR(deg, -0.05 * 180.0 / M_PI, 1e-6);
}

TEST(ScanProcessorTest, SpeckleFilterRemovesIsolatedSpikePreservesWall) {
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> ranges = {2.0f, 2.02f, 2.05f, 0.40f, 2.03f, 2.01f, inf, 5.0f, inf};
  const size_t removed = ApplySpeckleFilter(ranges, 0.25f);

  EXPECT_EQ(removed, 2U);
  EXPECT_FALSE(std::isfinite(ranges[3]));
  EXPECT_FALSE(std::isfinite(ranges[7]));
  EXPECT_FLOAT_EQ(ranges[2], 2.05f);
  EXPECT_FLOAT_EQ(ranges[4], 2.03f);
}

TEST(ScanProcessorTest, TiltProjectionScalesRangeAndRejectsExcessiveTilt) {
  const double pitch = 10.0 * M_PI / 180.0;
  const float proj = ProjectRangeToHorizontal(2.0f, 0.0, 0.0, pitch, 0.25);
  EXPECT_NEAR(proj, 2.0f * std::cos(pitch), 1e-4f);

  const float rejected = ProjectRangeToHorizontal(2.0f, 0.0, 0.0, 20.0 * M_PI / 180.0, 0.25);
  EXPECT_FALSE(std::isfinite(rejected));
}

TEST(ScanProcessorTest, TiltTransformRejectsNaNAndProjectsAzimuthAndRange) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(TiltTransform::FromRollPitch(nan, 0.0, 0.25).valid);
  EXPECT_FALSE(TiltTransform::FromRollPitch(0.0, nan, 0.25).valid);

  const double pitch = 10.0 * M_PI / 180.0;
  const TiltTransform t = TiltTransform::FromRollPitch(0.0, pitch, 0.25);
  ASSERT_TRUE(t.valid);
  double out_angle = 0.0;
  double out_range = 0.0;
  t.ProjectFullCosSin(2.0, 1.0, 0.0, out_angle, out_range);
  EXPECT_NEAR(out_angle, 0.0, 1e-9);
  EXPECT_NEAR(out_range, 2.0 * std::cos(pitch), 1e-6);
}

TEST(ScanProcessorTest, DeskewPointSE2CompensatesMotionAndHandlesNonFinite) {
  // Pure forward motion (vx=1.0 m/s, scan_time=0.1 s, frac=0.0): point at x=2.0 m moves closer by 0.1 m.
  const DeskewedPoint p = DeskewPointSE2(2.0, 0.0, 0.0, 0.1, 1.0, 0.0);
  EXPECT_NEAR(p.angle_rad, 0.0, 1e-9);
  EXPECT_NEAR(p.range_m, 1.9, 1e-6);

  // Non-finite velocity or fraction must not produce NaN.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const DeskewedPoint p_nan_v = DeskewPointSE2(2.0, 0.5, 0.0, 0.1, nan, nan);
  EXPECT_DOUBLE_EQ(p_nan_v.angle_rad, 0.5);
  EXPECT_DOUBLE_EQ(p_nan_v.range_m, 2.0);

  const DeskewedPoint p_nan_f = DeskewPointSE2(2.0, 0.5, nan, 0.1, 1.0, 0.5);
  EXPECT_DOUBLE_EQ(p_nan_f.angle_rad, 0.5);
  EXPECT_DOUBLE_EQ(p_nan_f.range_m, 2.0);
}

TEST(ScanProcessorTest, SpeckleFilterIgnoresNaNThresholdAndWrapsBoundary) {
  std::vector<float> ranges = {0.5f, 2.0f, 2.01f, 2.02f, 2.0f};
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(ApplySpeckleFilter(ranges, nan), 0U);
  EXPECT_FLOAT_EQ(ranges[0], 0.5f);

  // Boundary index 0 is isolated between index 4 (2.0) and index 1 (2.0).
  EXPECT_EQ(ApplySpeckleFilter(ranges, 0.25f), 1U);
  EXPECT_FALSE(std::isfinite(ranges[0]));
  EXPECT_FLOAT_EQ(ranges[4], 2.0f);
}

TEST(ScanProcessorTest, SanitizesInvalidConfigAndGuardsDeskewAndTiltOverflow) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  ScanFilterConfig bad{};
  bad.speckle_max_neighbor_diff_m = -1.0f;
  bad.deskew_min_wz_rad_s = nan;
  bad.deskew_min_vx_mps = -0.5;
  bad.deskew_sign = 0.0;
  bad.min_intensity = 999;
  bad.max_tilt_rad = inf;
  const ScanFilterConfig clean = SanitizeScanFilterConfig(bad);
  EXPECT_GT(clean.speckle_max_neighbor_diff_m, 0.0f);
  EXPECT_GE(clean.deskew_min_wz_rad_s, 0.0);
  EXPECT_GE(clean.deskew_min_vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(clean.deskew_sign, 1.0);
  EXPECT_EQ(clean.min_intensity, 255);
  EXPECT_LE(clean.max_tilt_rad, 1.5);

  // Huge finite roll/pitch must not overflow squared comparison and pass as valid.
  EXPECT_FALSE(TiltTransform::FromRollPitch(1e200, 1e200, 0.25).valid);

  // Direct DeskewPointSE2CosSin rejects non-positive/NaN range safely.
  const DeskewedPoint bad_r = DeskewPointSE2CosSin(0.0, 1.0, 0.0, 0.1, 0.5, 0.0);
  EXPECT_FALSE(std::isfinite(bad_r.range_m));
  const DeskewedPoint bad_v = DeskewPointSE2CosSin(2.0, 1.0, 0.0, 0.1, nan, 0.0);
  EXPECT_DOUBLE_EQ(bad_v.range_m, 2.0);
  EXPECT_NEAR(bad_v.angle_rad, 0.0, 1e-9);

  // Non-positive range or NaN thresholds in DeskewPointSE2 do not corrupt output.
  const DeskewedPoint zero_r = DeskewPointSE2(0.0, 0.5, 0.0, 0.1, 1.0, 0.5);
  EXPECT_DOUBLE_EQ(zero_r.range_m, 0.0);
  EXPECT_DOUBLE_EQ(zero_r.angle_rad, 0.5);
  const DeskewedPoint nan_thresh = DeskewPointSE2(2.0, 0.0, 0.0, 0.1, 1.0, 0.0, nan, nan, 1.0);
  EXPECT_NEAR(nan_thresh.range_m, 1.9, 1e-6);
}

TEST(ScanProcessorTest, DeskewSE2AppliesLateralLeverArmVelocity) {
  // Pure yaw rotation wz=1.0 rad/s with LiDAR offset x=-0.0577 m gives vy_lidar = -0.0577 m/s.
  // For a point at angle=pi/2 (y=2.0 m, x=0.0 m) and dt=0.1 s with wz=0 (isolating vy_mps):
  // p_y_deskewed = 2.0 - vy_mps * dt = 2.0 - (-0.0577) * 0.1 = 2.00577 m.
  const DeskewedPoint p = DeskewPointSE2(
      2.0, M_PI / 2.0, 0.0, 0.1, 0.0, 0.0, 0.005, 0.005, 1.0, -0.0577);
  EXPECT_NEAR(p.range_m, 2.00577, 1e-5);
  EXPECT_NEAR(p.angle_rad, M_PI / 2.0, 1e-5);
}

}  // namespace
}  // namespace umeonigiri_lidar
