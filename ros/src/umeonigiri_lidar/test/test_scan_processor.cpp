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

}  // namespace
}  // namespace umeonigiri_lidar
