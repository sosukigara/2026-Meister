// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <limits>

#include "umeonigiri_vision/rknn_score_sum_guard.hpp"

namespace umeonigiri_vision
{
namespace
{

TEST(RknnScoreSumGuard, FallsBackWhenScoreSumSaturatesBelowThreshold)
{
  // Exact yolov8n-zoo.rknn Branch 0 (80x80) and Branch 1 (40x40) quantization params on RK3588:
  // max representable score_sum is 0.0170 (80x80) and 0.0382 (40x40).
  int8_t thres = 0;
  EXPECT_FALSE(CanPruneWithScoreSum(0.35F, -128, 0.00006656F, thres));
  EXPECT_FALSE(CanPruneWithScoreSum(0.25F, -128, 0.00014980F, thres));
  EXPECT_FALSE(CanPruneWithScoreSum(0.45F, -128, 0.00014980F, thres));
}

TEST(RknnScoreSumGuard, EnablesPruningWhenHeadroomCoversThreshold)
{
  // Exact yolov8n-zoo.rknn Branch 2 (20x20) quantization params: max representable is 0.4944.
  int8_t thres = 0;
  ASSERT_TRUE(CanPruneWithScoreSum(0.35F, -128, 0.00193868F, thres));
  EXPECT_EQ(thres, 52);

  ASSERT_TRUE(CanPruneWithScoreSum(0.25F, -128, 0.00193868F, thres));
  EXPECT_EQ(thres, 0);

  // Above 0.4944 must fall back rather than silently dropping the scale.
  EXPECT_FALSE(CanPruneWithScoreSum(0.50F, -128, 0.00193868F, thres));
}

TEST(RknnScoreSumGuard, ClampsLowThresholdAndRejectsInvalidInputs)
{
  int8_t thres = 42;
  ASSERT_TRUE(CanPruneWithScoreSum(-10.0F, -128, 0.01F, thres));
  EXPECT_EQ(thres, -128);

  EXPECT_FALSE(CanPruneWithScoreSum(0.25F, -128, 0.0F, thres));
  EXPECT_FALSE(CanPruneWithScoreSum(0.25F, -128, -0.01F, thres));
  EXPECT_FALSE(CanPruneWithScoreSum(std::numeric_limits<float>::quiet_NaN(), -128, 0.01F, thres));
}
TEST(RknnScoreSumGuard, SaturatedQuantizedHybridMustNotPrune) {
  EXPECT_FALSE(CanUseFloatScoreSum(true, 0.35F, -128, 0.00006656F));
  EXPECT_TRUE(CanUseFloatScoreSum(false, 0.35F, -128, 0.00006656F));
}

}  // namespace
}  // namespace umeonigiri_vision
