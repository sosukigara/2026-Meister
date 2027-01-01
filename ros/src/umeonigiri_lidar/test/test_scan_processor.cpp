#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "umeonigiri_lidar/motion_history_buffer.hpp"
#include "umeonigiri_lidar/point_transform.hpp"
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

double LineFitRmse(const std::vector<std::pair<double, double>>& pts) {
  if (pts.size() < 3) return 0.0;
  double mx = 0.0, my = 0.0;
  for (const auto& p : pts) { mx += p.first; my += p.second; }
  mx /= static_cast<double>(pts.size());
  my /= static_cast<double>(pts.size());
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (const auto& p : pts) {
    const double dx = p.first - mx, dy = p.second - my;
    sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
  }
  // Smallest eigenvalue of the 2x2 covariance -> RMS perpendicular distance.
  const double tr = sxx + syy;
  const double disc = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
  const double lambda_min = 0.5 * (tr - disc);
  return std::sqrt(std::max(0.0, lambda_min) / static_cast<double>(pts.size()));
}

TEST(ScanProcessorTest, AngularAccelDeskewEliminatesWallSmear) {
  const double kT = 0.1;
  const double kT0Ns = 1.0e9;
  const double vx = 0.10;
  // Linear angular acceleration 0 -> 1.0 rad/s across the 100 ms scan.
  auto wz_at = [&](double t) { return 10.0 * t; };
  // High-resolution true pose history for synthetic raw point generation.
  const int kFine = 1000;
  std::array<double, 5001> px{}, py{}, th{};
  (void)kFine;
  double x = 0.0, y = 0.0, theta = 0.0;
  const double dt = kT / 1000.0;
  for (int i = 0; i <= 1000; ++i) {
    const double t = i * dt;
    px[static_cast<std::size_t>(i)] = x;
    py[static_cast<std::size_t>(i)] = y;
    th[static_cast<std::size_t>(i)] = theta;
    const double w = wz_at(t + 0.5 * dt);
    const double thm = theta + 0.5 * w * dt;
    x += dt * vx * std::cos(thm);
    y += dt * vx * std::sin(thm);
    theta += w * dt;
  }
  std::vector<PendingPoint> pending;
  std::vector<std::pair<double, double>> raw_pts;
  for (int i = 0; i < 180; ++i) {
    const double f = static_cast<double>(i) / 179.0;
    const int ti = std::min(1000, static_cast<int>(f * 1000.0 + 0.5));
    const double oy = py[static_cast<std::size_t>(ti)];
    const double ot = th[static_cast<std::size_t>(ti)];
    // World wall y = 2.0; scan beams in sensor frame within the front arc.
    const double phi = -0.5 + 1.0 * f;
    const double denom = std::sin(ot + phi);
    if (denom < 0.15) continue;
    const double range = (2.0 - oy) / denom;
    if (range < 0.5 || range > 20.0) continue;
    const double rx = range * std::cos(phi);
    const double ry = range * std::sin(phi);
    pending.push_back({static_cast<float>(rx), static_cast<float>(ry),
                       static_cast<float>(f), 100});
    raw_pts.emplace_back(rx, ry);
  }
  ASSERT_GT(pending.size(), 30U);

  MotionHistoryBuffer history;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.01 * i;
    history.Push({static_cast<int64_t>(kT0Ns + 1e9 * t), vx, 0.0, wz_at(t), 0.0, 0.0});
  }
  MotionDeskewTable table;
  ASSERT_TRUE(history.BuildDeskewTable(static_cast<int64_t>(kT0Ns + 1e9 * kT), kT,
                                       0.0, 0.0, 0.3, table));
  ASSERT_TRUE(table.active);

  std::vector<std::pair<double, double>> fixed_pts;
  std::vector<std::pair<double, double>> const_pts;
  for (const auto& p : pending) {
    const DeskewKnot d = InterpolateMotion(table, static_cast<double>(p.fraction));
    const double c = std::cos(d.dtheta), sn = std::sin(d.dtheta);
    const double ax = static_cast<double>(p.x) - d.dx;
    const double ay = static_cast<double>(p.y) - d.dy;
    fixed_pts.emplace_back(c * ax + sn * ay, -sn * ax + c * ay);
    // Baseline fixed-velocity deskew uses the latest snapshot (wz=1.0) for the whole scan.
    const DeskewedPoint old_p = DeskewPointSE2(
        std::hypot(p.x, p.y), std::atan2(p.y, p.x), p.fraction, kT, vx, 1.0, 0.02, 0.05, 1.0);
    const_pts.emplace_back(old_p.range_m * std::cos(old_p.angle_rad),
                           old_p.range_m * std::sin(old_p.angle_rad));
  }
  const double fixed_rmse = LineFitRmse(fixed_pts);
  const double old_rmse = LineFitRmse(const_pts);
  EXPECT_GT(old_rmse, 0.002);
  EXPECT_LT(fixed_rmse, 0.0005);
  EXPECT_LE(fixed_rmse * 10.0, old_rmse);
}

TEST(ScanProcessorTest, UartLatencyCompensationShiftsStampMonotonically) {
  const int64_t latency_ns = 3000000;
  const int64_t s0 = CompensateLatencyNs(2000000000LL, latency_ns);
  const int64_t s1 = CompensateLatencyNs(2100000000LL, latency_ns);
  const int64_t s2 = CompensateLatencyNs(2200000000LL, latency_ns);
  EXPECT_EQ(s0, 1997000000LL);
  EXPECT_EQ(s1, s0 + 100000000LL);
  EXPECT_EQ(s2, s1 + 100000000LL);
  EXPECT_GT(s1, s0);
  EXPECT_GT(s2, s1);
  EXPECT_EQ(CompensateLatencyNs(1000000LL, latency_ns), 0);
  EXPECT_EQ(CompensateLatencyNs(0LL, latency_ns), 0);
  EXPECT_EQ(CompensateLatencyNs(-5LL, latency_ns), 0);
}

TEST(ScanProcessorTest, BuildDeskewTableAppliesThresholdsSignAndClear) {
  MotionHistoryBuffer history;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.01 * i;
    // Small yaw below min_wz must be ignored; vx below min_vx must be ignored too.
    history.Push({static_cast<int64_t>(1e9 + 1e9 * t), 0.005, 0.0, 0.01, 0.0, 0.0});
  }
  MotionDeskewTable table;
  ASSERT_TRUE(history.BuildDeskewTable(static_cast<int64_t>(1.11e9), 0.1, 0.0, 0.0, 0.3,
                                       table, 0.02, 0.05, 1.0));
  ASSERT_TRUE(table.active);
  EXPECT_NEAR(table.knots[0].dtheta, 0.0, 1e-9);
  EXPECT_NEAR(table.knots[0].dx, 0.0, 1e-9);

  MotionHistoryBuffer fast;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.01 * i;
    fast.Push({static_cast<int64_t>(1e9 + 1e9 * t), 0.0, 0.0, 0.5, 0.0, 0.0});
  }
  MotionDeskewTable pos;
  MotionDeskewTable neg;
  ASSERT_TRUE(fast.BuildDeskewTable(static_cast<int64_t>(1.11e9), 0.1, 0.0, 0.0, 0.3,
                                    pos, 0.02, 0.05, 1.0));
  ASSERT_TRUE(fast.BuildDeskewTable(static_cast<int64_t>(1.11e9), 0.1, 0.0, 0.0, 0.3,
                                    neg, 0.02, 0.05, -1.0));
  EXPECT_GT(pos.knots[0].dtheta, 0.03);
  EXPECT_NEAR(neg.knots[0].dtheta, -pos.knots[0].dtheta, 1e-9);

  history.Clear();
  EXPECT_FALSE(history.BuildDeskewTable(static_cast<int64_t>(1.11e9), 0.1, 0.0, 0.0, 0.3,
                                        table));
}

TEST(ScanProcessorTest, SpeckleFilterWithGapPreservesSparseWallAndRejectsSpikes) {
  const float inf = std::numeric_limits<float>::infinity();
  // Sparse wall with empty bins between valid points must survive with max_neighbor_gap=2.
  std::vector<float> sparse_wall = {2.0f, inf, 2.02f, inf, 2.04f, inf, 2.01f};
  std::vector<float> scratch;
  EXPECT_EQ(ApplySpeckleFilter(sparse_wall, 0.25f, scratch, 2), 0U);
  EXPECT_FLOAT_EQ(sparse_wall[0], 2.0f);
  EXPECT_FLOAT_EQ(sparse_wall[2], 2.02f);
  EXPECT_FLOAT_EQ(sparse_wall[4], 2.04f);
  EXPECT_FLOAT_EQ(sparse_wall[6], 2.01f);

  // Isolated spike between finite wall points is still removed (first finite neighbor stops scan).
  std::vector<float> wall_with_spike = {2.0f, 2.02f, 0.40f, 2.03f, 2.01f};
  EXPECT_EQ(ApplySpeckleFilter(wall_with_spike, 0.25f, scratch, 2), 1U);
  EXPECT_FALSE(std::isfinite(wall_with_spike[2]));

  // Isolated spike surrounded by inf between wall points is also removed.
  std::vector<float> sparse_spike = {2.0f, inf, 5.0f, inf, 2.0f};
  EXPECT_EQ(ApplySpeckleFilter(sparse_spike, 0.25f, scratch, 2), 1U);
  EXPECT_FALSE(std::isfinite(sparse_spike[2]));
}

TEST(ScanProcessorTest, StationaryFastPathMatchesAddPoint) {
  PointTransformConfig cfg{};
  cfg.bins = 500;
  cfg.clockwise = true;
  cfg.angle_offset_deg = 0.0;
  cfg.range_min = 0.12;
  cfg.range_max = 12.0;
  cfg.filter.min_intensity = 15;
  cfg.filter.deskew_enabled = false;
  ScanPointTransformer tf(cfg);

  const TiltTransform tilt{};
  std::vector<float> ref_ranges(500, std::numeric_limits<float>::infinity());
  std::vector<float> ref_ints(500, 0.0f);
  std::vector<float> fast_ranges(500, std::numeric_limits<float>::infinity());
  std::vector<float> fast_ints(500, 0.0f);
  std::vector<PendingPoint> pending;

  for (int i = 0; i < 50; ++i) {
    // Offset off exact half-bin boundaries where LUT+atan2 round-trip noise can flip lround.
    const double angle_deg = i * 7.1 + 0.13;
    const uint16_t dist_mm = static_cast<uint16_t>(500 + (i % 7) * 200);
    const uint8_t inten = 120;
    tf.AddPoint(angle_deg, static_cast<double>(i) / 50.0, 0.1, 0.0, 0.0, 0.0, false, tilt,
                dist_mm, inten, ref_ranges, ref_ints);
    tf.AddPendingPoint(angle_deg, static_cast<double>(i) / 50.0, false, tilt,
                       dist_mm, inten, pending);
  }
  MotionDeskewTable inactive{};
  tf.ProcessPendingScan(pending, inactive, fast_ranges, fast_ints);

  for (std::size_t i = 0; i < ref_ranges.size(); ++i) {
    if (std::isfinite(ref_ranges[i])) {
      ASSERT_TRUE(std::isfinite(fast_ranges[i]));
      EXPECT_NEAR(fast_ranges[i], ref_ranges[i], 1e-5f);
      EXPECT_FLOAT_EQ(fast_ints[i], ref_ints[i]);
    } else {
      EXPECT_FALSE(std::isfinite(fast_ranges[i]));
    }
  }
}
TEST(ScanProcessorTest, CosSinDegWrapsArbitraryAnglesAndRejectsNonFinite) {
  double c = 0.0;
  double s = 0.0;
  detail::CosSinDeg(1080.0, c, s);
  EXPECT_NEAR(c, 1.0, 1e-6);
  EXPECT_NEAR(s, 0.0, 1e-6);
  detail::CosSinDeg(1170.0, c, s);
  EXPECT_NEAR(c, 0.0, 1e-6);
  EXPECT_NEAR(s, 1.0, 1e-6);
  detail::CosSinDeg(-720.0, c, s);
  EXPECT_NEAR(c, 1.0, 1e-6);
  EXPECT_NEAR(s, 0.0, 1e-6);

  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity()}) {
    detail::CosSinDeg(invalid, c, s);
    EXPECT_EQ(c, 1.0);
    EXPECT_EQ(s, 0.0);
  }
}

}  // namespace umeonigiri_lidar
