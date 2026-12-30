#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "umeonigiri_vision/image_enhancer.hpp"

namespace umeonigiri_vision
{
namespace
{

TEST(ImageEnhancerTest, BypassesWellLitHighContrastFrame)
{
  cv::Mat img(120, 160, CV_8UC3, cv::Scalar(160, 160, 160));
  img(cv::Rect(0, 0, 80, 120)).setTo(cv::Scalar(90, 90, 90));
  cv::Mat out;
  LowLightConfig cfg{};
  EXPECT_FALSE(EnhanceLowLightIfNeeded(img, out, cfg));
  EXPECT_TRUE(out.empty());
}

TEST(ImageEnhancerTest, BrightensDarkFrame)
{
  cv::Mat img(120, 160, CV_8UC3, cv::Scalar(35, 35, 35));
  cv::Mat out;
  LowLightConfig cfg{};
  ASSERT_TRUE(EnhanceLowLightIfNeeded(img, out, cfg));
  ASSERT_EQ(out.size(), img.size());
  const LumaStats before = EstimateLumaStats(img, 8);
  const LumaStats after = EstimateLumaStats(out, 8);
  EXPECT_GT(after.mean, before.mean + 15.0F);
}

TEST(ImageEnhancerTest, SafelyHandlesEmptyAndNonBgrImages)
{
  cv::Mat empty_in;
  cv::Mat out;
  EXPECT_FALSE(EnhanceLowLightIfNeeded(empty_in, out));

  cv::Mat gray(64, 64, CV_8UC1, cv::Scalar(10));
  EXPECT_FALSE(EnhanceLowLightIfNeeded(gray, out));
}

}  // namespace
}  // namespace umeonigiri_vision
