#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_vision/box_background_filter.hpp"

namespace umeonigiri_vision
{
namespace
{

struct FilterTestBox
{
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
  int class_id = 0;
};

TEST(BoxBackgroundFilterTest, RejectsFullFrameEdgeBarBorderHuggingAndHugeSurface)
{
  BackgroundBoxFilterConfig cfg{};
  const int fw = 640;
  const int fh = 360;

  // Full-frame box (95% x 95%)
  EXPECT_TRUE(IsBackgroundOrFrameBox(16.0F, 9.0F, 624.0F, 351.0F, -1, fw, fh, cfg));
  // Frame-spanning edge bar (width 90%, area ~15%)
  EXPECT_TRUE(IsBackgroundOrFrameBox(30.0F, 0.0F, 606.0F, 60.0F, -1, fw, fh, cfg));
  // Large box touching 3 borders (x0=0, y0=0, y1=fh, width=30% -> area 30%)
  EXPECT_TRUE(IsBackgroundOrFrameBox(0.0F, 0.0F, 192.0F, 360.0F, -1, fw, fh, cfg));
  // Huge COCO dining table (60) covering ~40% of frame
  EXPECT_TRUE(IsBackgroundOrFrameBox(100.0F, 80.0F, 520.0F, 300.0F, 60, fw, fh, cfg));
}

TEST(BoxBackgroundFilterTest, PreservesNormalForegroundObjectsAndRejectsNaN)
{
  BackgroundBoxFilterConfig cfg{};
  const int fw = 640;
  const int fh = 360;
  const float nan = std::numeric_limits<float>::quiet_NaN();

  std::vector<FilterTestBox> boxes = {
    {220.0F, 80.0F, 330.0F, 260.0F, 0.85F, 67},   // cell phone
    {180.0F, 240.0F, 250.0F, 275.0F, 0.80F, -1},  // key
    {430.0F, 140.0F, 580.0F, 250.0F, 0.78F, 66},  // keyboard
    {10.0F, 10.0F, 630.0F, 350.0F, 0.70F, -1},    // full frame -> dropped
    {nan, 10.0F, 100.0F, 100.0F, 0.90F, 0},       // NaN -> dropped
  };
  FilterBackgroundBoxes(boxes, fw, fh, cfg);
  ASSERT_EQ(boxes.size(), 3U);
  EXPECT_EQ(boxes[0].class_id, 67);
  EXPECT_EQ(boxes[1].class_id, -1);
  EXPECT_EQ(boxes[2].class_id, 66);
  // 4-border touch is rejected unconditionally even with generous max_area_ratio
  BackgroundBoxFilterConfig relaxed{};
  relaxed.max_area_ratio = 1.0F;
  relaxed.max_side_ratio = 1.0F;
  relaxed.edge_touch_max_side_ratio = 0.0F;
  relaxed.corner_touch_max_area = 0.0F;
  EXPECT_TRUE(IsBackgroundOrFrameBox(0.0F, 0.0F, 640.0F, 360.0F, -1, fw, fh, relaxed));

  // Bottom monitor bezel (width 76%, touching bottom border) -> rejected
  EXPECT_TRUE(IsBackgroundOrFrameBox(150.0F, 285.0F, 636.0F, 360.0F, -1, fw, fh, cfg));
  // Left wire rack (height 76%, touching left border) -> rejected
  EXPECT_TRUE(IsBackgroundOrFrameBox(0.0F, 0.0F, 95.0F, 275.0F, -1, fw, fh, cfg));
  // Lower-left corner gap (touches left+bottom corner, area 5.8%) -> rejected
  EXPECT_TRUE(IsBackgroundOrFrameBox(0.0F, 240.0F, 112.0F, 360.0F, -1, fw, fh, cfg));
  // 1-edge touching normal remote (top edge, height 32%) & white box (right edge, height 38%) -> kept
  EXPECT_FALSE(IsBackgroundOrFrameBox(270.0F, 0.0F, 345.0F, 116.0F, 65, fw, fh, cfg));
  EXPECT_FALSE(IsBackgroundOrFrameBox(520.0F, 60.0F, 640.0F, 196.0F, -1, fw, fh, cfg));
  // Centered large foreground object (width 70%, touching 0 borders) -> kept
  EXPECT_FALSE(IsBackgroundOrFrameBox(96.0F, 60.0F, 544.0F, 240.0F, -1, fw, fh, cfg));
}

TEST(BoxBackgroundFilterTest, SuppressesNestedFastSamDuplicates)
{
  std::vector<FilterTestBox> boxes = {
    {130.0F, 40.0F, 190.0F, 100.0F, 0.83F, -1},  // ESP32 inner module (higher score)
    {115.0F, 30.0F, 210.0F, 115.0F, 0.78F, -1},  // Full PCB enclosing inner module
    {300.0F, 120.0F, 380.0F, 170.0F, 0.85F, -1}, // Distinct object elsewhere
  };
  SuppressNestedDuplicates(boxes, 0.45F, 0.80F);
  ASSERT_EQ(boxes.size(), 2U);
  EXPECT_FLOAT_EQ(boxes[0].score, 0.85F);
  EXPECT_FLOAT_EQ(boxes[1].score, 0.83F);
}

TEST(BoxBackgroundFilterTest, RejectsUniformSpecularGlareButKeepsTexturedWhiteObject)
{
  cv::Mat img(200, 300, CV_8UC3, cv::Scalar(30, 30, 30));
  // Uniform blown-out overhead lamp reflection
  cv::rectangle(img, cv::Rect(30, 30, 80, 70), cv::Scalar(246, 245, 244), cv::FILLED);
  EXPECT_TRUE(IsSpecularHighlightBox(img, 30.0F, 30.0F, 110.0F, 100.0F));

  // White remote with dark LCD screen and button texture
  cv::rectangle(img, cv::Rect(160, 20, 70, 150), cv::Scalar(242, 242, 240), cv::FILLED);
  cv::rectangle(img, cv::Rect(174, 90, 42, 55), cv::Scalar(90, 95, 92), cv::FILLED);
  cv::circle(img, cv::Point(195, 55), 14, cv::Scalar(160, 165, 170), cv::FILLED);
  EXPECT_FALSE(IsSpecularHighlightBox(img, 160.0F, 20.0F, 230.0F, 170.0F));
}

}  // namespace
}  // namespace umeonigiri_vision
