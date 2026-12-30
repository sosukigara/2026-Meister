#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "umeonigiri_vision/cross_class_nms.hpp"

namespace umeonigiri_vision
{
namespace
{

struct TestBox
{
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
  int class_id = 0;
};

TEST(CrossClassNmsTest, SuppressesOverlappingLowerScoreDifferentClass)
{
  std::vector<TestBox> boxes = {
    {10.0F, 10.0F, 110.0F, 110.0F, 0.55F, 63},  // laptop (lower)
    {12.0F, 12.0F, 112.0F, 112.0F, 0.85F, 62},  // tv (higher)
  };
  SuppressCrossClassDuplicates(boxes, 0.72F);
  ASSERT_EQ(boxes.size(), 1U);
  EXPECT_EQ(boxes[0].class_id, 62);
  EXPECT_FLOAT_EQ(boxes[0].score, 0.85F);
}

TEST(CrossClassNmsTest, PreservesNestedSmallObjectAndSameClassBoxes)
{
  std::vector<TestBox> boxes = {
    {0.0F, 0.0F, 200.0F, 200.0F, 0.90F, 60},     // dining table
    {40.0F, 40.0F, 90.0F, 90.0F, 0.75F, 41},     // cup inside table (low IoU)
    {2.0F, 2.0F, 198.0F, 198.0F, 0.60F, 60},     // same class left to class-aware NMS
  };
  SuppressCrossClassDuplicates(boxes, 0.72F);
  EXPECT_EQ(boxes.size(), 3U);
}

TEST(CrossClassNmsTest, DropsNaNAndDegenerateBoxes)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<TestBox> boxes = {
    {nan, 0.0F, 10.0F, 10.0F, 0.99F, 1},
    {0.0F, 0.0F, 10.0F, 10.0F, nan, 2},
    {50.0F, 0.0F, 10.0F, 10.0F, 0.90F, 3},
    {10.0F, 10.0F, 50.0F, 50.0F, 0.70F, 4},
  };
  SuppressCrossClassDuplicates(boxes, 0.72F);
  ASSERT_EQ(boxes.size(), 1U);
  EXPECT_EQ(boxes[0].class_id, 4);
}

TEST(CrossClassNmsTest, EmptyVectorIsSafe)
{
  std::vector<TestBox> boxes;
  SuppressCrossClassDuplicates(boxes, 0.72F);
  EXPECT_TRUE(boxes.empty());
}

}  // namespace
}  // namespace umeonigiri_vision
