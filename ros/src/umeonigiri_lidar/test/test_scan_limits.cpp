// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <vector>

#include "umeonigiri_lidar/point_transform.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

namespace umeonigiri_lidar {
namespace {

TEST(ScanLimitsTest, PendingPointLimitBoundsNonWrappingAccumulation) {
  EXPECT_EQ(PendingPointLimit(500), 4096U);
  EXPECT_EQ(PendingPointLimit(2000), 8000U);
  EXPECT_EQ(PendingPointLimit(-1), 4096U);

  PointTransformConfig cfg{};
  cfg.bins = 500;
  cfg.clockwise = false;
  cfg.range_min = 0.12;
  cfg.range_max = 12.0;
  cfg.filter.min_intensity = 0;
  ScanPointTransformer transformer(cfg);
  const TiltTransform tilt{};
  std::vector<PendingPoint> pending;
  const std::size_t limit = PendingPointLimit(cfg.bins);

  for (int i = 0; i < 10000; ++i) {
    if (PendingPointLimitReached(pending.size(), cfg.bins)) {
      pending.clear();
    }
    const double angle_deg = 10.0 + static_cast<double>(i % 300) * 0.1;
    transformer.AddPendingPoint(angle_deg, 0.0, false, tilt, 1000, 100, pending);
    ASSERT_LE(pending.size(), limit);
  }
}

}  // namespace
}  // namespace umeonigiri_lidar
