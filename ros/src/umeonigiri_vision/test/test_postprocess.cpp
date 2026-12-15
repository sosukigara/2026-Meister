// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#include "umeonigiri_vision/dual_scale_fusion.hpp"
#include "umeonigiri_vision/nms.hpp"
#include "umeonigiri_vision/yolo_detector.hpp"

namespace umeonigiri_vision {
namespace {

constexpr int kStride = kYoloNumClasses + kYoloBBoxCols;

std::vector<float> MakeOutput() {
  return std::vector<float>(static_cast<size_t>(kStride) * kYoloGridCells, 0.0f);
}

void SetCell(std::vector<float>& out, int cell, double cx, double cy, double w,
             double h, int class_id, float score) {
  const size_t a = static_cast<size_t>(cell);
  const size_t stride = kYoloGridCells;
  out[0 * stride + a] = static_cast<float>(cx);
  out[1 * stride + a] = static_cast<float>(cy);
  out[2 * stride + a] = static_cast<float>(w);
  out[3 * stride + a] = static_cast<float>(h);
  out[(kYoloBBoxCols + class_id) * stride + a] = score;
}

std::vector<Detection> Decode(const std::vector<float>& out, float conf = 0.25f) {
  return YoloPostprocess(out, kYoloGridCells, 1.0, 0, 0, 640, 640, conf, 0.45f);
}

TEST(CocoClasses, HasEightyNames) {
  EXPECT_EQ(CocoClasses().size(), static_cast<size_t>(kYoloNumClasses));
  EXPECT_EQ(CocoClasses()[0], "person");
  EXPECT_EQ(CocoClasses()[79], "toothbrush");
}

TEST(YoloPostprocess, RejectsWrongElementCount) {
  EXPECT_THROW(Decode(std::vector<float>(10, 0.0f)), std::runtime_error);
}

TEST(YoloPostprocess, RejectsNonPositiveRatio) {
  EXPECT_THROW(
      YoloPostprocess(MakeOutput(), kYoloGridCells, 0.0, 0, 0, 640, 640, 0.25f,
                      0.45f),
      std::invalid_argument);
}

TEST(YoloPostprocess, EmptyWhenNothingPassesThreshold) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 5, 100, 100, 20, 20, 3, 0.10f);
  EXPECT_TRUE(Decode(out, 0.25f).empty());
}

TEST(YoloPostprocess, ConvertsCxCyWhToXyxy) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 7, 200.0, 150.0, 40.0, 20.0, 5, 0.9f);
  const std::vector<Detection> dets = Decode(out);
  ASSERT_EQ(dets.size(), 1U);
  EXPECT_NEAR(dets[0].x1, 180.0f, 1e-4);
  EXPECT_NEAR(dets[0].y1, 140.0f, 1e-4);
  EXPECT_NEAR(dets[0].x2, 220.0f, 1e-4);
  EXPECT_NEAR(dets[0].y2, 160.0f, 1e-4);
  EXPECT_EQ(dets[0].class_id, 5);
  EXPECT_EQ(dets[0].class_name, "bus");
  EXPECT_FLOAT_EQ(dets[0].confidence, 0.9f);
}

TEST(YoloPostprocess, PicksHighestScoringClassPerCell) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 1, 100.0, 100.0, 10.0, 10.0, 1, 0.30f);
  SetCell(out, 1, 100.0, 100.0, 10.0, 10.0, 44, 0.80f);
  const std::vector<Detection> dets = Decode(out);
  ASSERT_EQ(dets.size(), 1U);
  EXPECT_EQ(dets[0].class_id, 44);
  EXPECT_EQ(dets[0].class_name, "spoon");
}

TEST(YoloPostprocess, ClampsToImageBounds) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 3, 5.0, 5.0, 20.0, 20.0, 2, 0.7f);
  SetCell(out, 4, 635.0, 635.0, 20.0, 20.0, 2, 0.7f);
  const std::vector<Detection> dets = Decode(out);
  ASSERT_EQ(dets.size(), 2U);
  for (const Detection& d : dets) {
    EXPECT_GE(d.x1, 0.0f);
    EXPECT_GE(d.y1, 0.0f);
    EXPECT_LE(d.x2, 640.0f);
    EXPECT_LE(d.y2, 640.0f);
  }
}

TEST(YoloPostprocess, UndoesLetterboxPadAndScale) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 2, 200.0, 100.0, 50.0, 20.0, 0, 0.5f);
  const std::vector<Detection> dets =
      YoloPostprocess(out, kYoloGridCells, 0.5, 20, 10, 640, 480, 0.25f,
                      0.45f);
  ASSERT_EQ(dets.size(), 1U);
  EXPECT_NEAR((dets[0].x1 + dets[0].x2) / 2.0f, 360.0f, 1e-3);
  EXPECT_NEAR((dets[0].y1 + dets[0].y2) / 2.0f, 180.0f, 1e-3);
}

TEST(YoloPostprocess, SuppressesOverlappingBoxes) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 10, 100.0, 100.0, 40.0, 40.0, 0, 0.90f);
  SetCell(out, 11, 102.0, 101.0, 40.0, 40.0, 0, 0.70f);
  EXPECT_EQ(Decode(out).size(), 1U);
}

TEST(YoloPostprocess, KeepsOverlappingBoxesOfDifferentClasses) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 10, 100.0, 100.0, 40.0, 40.0, 0, 0.90f);   // person
  SetCell(out, 11, 101.0, 101.0, 38.0, 38.0, 24, 0.75f);  // backpack
  const std::vector<Detection> dets = Decode(out);
  ASSERT_EQ(dets.size(), 2U);
  EXPECT_EQ(dets[0].class_id, 0);
  EXPECT_EQ(dets[1].class_id, 24);
}

TEST(YoloPostprocess, DropsDegenerateBoxesAfterClamp) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 30, -50.0, -50.0, 10.0, 10.0, 0, 0.95f);  // out of bounds
  SetCell(out, 31, 200.0, 200.0, 0.0, 20.0, 0, 0.95f);   // zero width
  EXPECT_TRUE(Decode(out).empty());
}

TEST(YoloPostprocess, KeepsDistantBoxes) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 12, 50.0, 50.0, 10.0, 10.0, 0, 0.9f);
  SetCell(out, 13, 300.0, 300.0, 10.0, 10.0, 1, 0.9f);
  EXPECT_EQ(Decode(out).size(), 2U);
}

TEST(YoloPostprocess, OrdersByDescendingScore) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 20, 50.0, 50.0, 10.0, 10.0, 0, 0.40f);
  SetCell(out, 21, 300.0, 300.0, 10.0, 10.0, 1, 0.95f);
  SetCell(out, 22, 500.0, 500.0, 10.0, 10.0, 2, 0.60f);
  const std::vector<Detection> dets = Decode(out);
  ASSERT_EQ(dets.size(), 3U);
  EXPECT_NEAR(dets[0].confidence, 0.95f, 1e-6);
  EXPECT_NEAR(dets[1].confidence, 0.60f, 1e-6);
  EXPECT_NEAR(dets[2].confidence, 0.40f, 1e-6);
}

TEST(YoloPostprocess, LeadingNaNInBlockDoesNotHideValidDetection) {
  std::vector<float> out = MakeOutput();
  // Cell 0 is block start (multiple of 16); cell 1 is in the same 16-wide block.
  SetCell(out, 0, 100.0, 100.0, 20.0, 20.0, 0,
          std::numeric_limits<float>::quiet_NaN());
  SetCell(out, 1, 200.0, 150.0, 40.0, 20.0, 0, 0.90f);
  const std::vector<Detection> dets = Decode(out);
  ASSERT_EQ(dets.size(), 1U);
  EXPECT_NEAR(dets[0].confidence, 0.90f, 1e-5);
}

TEST(YoloPostprocess, DropsNonFiniteScores) {
  std::vector<float> out = MakeOutput();
  SetCell(out, 2, 100.0, 100.0, 20.0, 20.0, 0,
          std::numeric_limits<float>::infinity());
  EXPECT_TRUE(Decode(out).empty());
}

TEST(YoloPostprocess, RejectsNonFiniteThresholds) {
  const std::vector<float> out = MakeOutput();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  EXPECT_THROW(
      YoloPostprocess(out, kYoloGridCells, 1.0, 0, 0, 640, 640, nan, 0.45f),
      std::invalid_argument);
  EXPECT_THROW(
      YoloPostprocess(out, kYoloGridCells, 1.0, 0, 0, 640, 640, 0.25f, inf),
      std::invalid_argument);
}

TEST(NonMaximumSuppression, EmptyInput) {
  EXPECT_TRUE(NonMaximumSuppression({}, {}, 0.0f, 0.45f).empty());
}

TEST(NonMaximumSuppression, RejectsMismatchedLengths) {
  EXPECT_THROW(NonMaximumSuppression({cv::Rect(0, 0, 1, 1)}, {}, 0.0f, 0.45f),
               std::invalid_argument);
}

TEST(NonMaximumSuppression, RejectsNonFiniteThresholds) {
  const std::vector<cv::Rect> boxes = {cv::Rect(0, 0, 10, 10)};
  const std::vector<float> scores = {0.9f};
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(NonMaximumSuppression(boxes, scores, nan, 0.45f),
               std::invalid_argument);
  EXPECT_THROW(NonMaximumSuppression(boxes, scores, 0.25f, nan),
               std::invalid_argument);
}

TEST(NonMaximumSuppression, DropsNonFiniteScores) {
  const std::vector<cv::Rect> boxes = {
      cv::Rect(0, 0, 10, 10),
      cv::Rect(50, 50, 10, 10),
      cv::Rect(100, 100, 10, 10),
  };
  const std::vector<float> scores = {
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      0.7f,
  };
  const auto keep = NonMaximumSuppression(boxes, scores, 0.2f, 0.45f);
  ASSERT_EQ(keep.size(), 1U);
  EXPECT_EQ(keep[0], 2);
}

TEST(NonMaximumSuppression, HandlesExtremeCoordinatesWithoutOverflow) {
  const int hi = std::numeric_limits<int>::max() - 10;
  const std::vector<cv::Rect> boxes = {
      cv::Rect(hi, hi, 100, 100),
      cv::Rect(hi, hi, 100, 100),
  };
  const std::vector<float> scores = {0.9f, 0.8f};
  const auto keep = NonMaximumSuppression(boxes, scores, 0.2f, 0.45f);
  ASSERT_EQ(keep.size(), 1U);
  EXPECT_EQ(keep[0], 0);
}

TEST(NonMaximumSuppression, KeepsNonOverlappingBoxes) {
  const std::vector<cv::Rect> boxes = {cv::Rect(0, 0, 10, 10),
                                       cv::Rect(100, 100, 10, 10)};
  const std::vector<float> scores = {0.5f, 0.4f};
  EXPECT_EQ(NonMaximumSuppression(boxes, scores, 0.0f, 0.45f).size(), 2U);
}

TEST(DualScaleFusion, RecoversSmallObjectOnlyDetectedInZoomCrop) {
  const std::vector<FusionBox> full = {
      {10.0f, 10.0f, 120.0f, 120.0f, 0.85f, 0},
  };
  const std::vector<FusionBox> crop = {
      {50.0f, 40.0f, 70.0f, 58.0f, 0.62f, 64},
  };
  const CropRegion roi{144, 81, 352, 198};
  const auto fused = FuseDualScaleBoxes(full, crop, roi, 0.45f);
  ASSERT_EQ(fused.size(), 2U);
  EXPECT_EQ(fused[0].class_id, 0);
  EXPECT_EQ(fused[1].class_id, 64);
  EXPECT_NEAR(fused[1].x0, 194.0f, 1e-4f);
  EXPECT_NEAR(fused[1].y0, 121.0f, 1e-4f);
}

TEST(DualScaleFusion, WeightedAveragesMatchingBoxesAndBoostsConfidence) {
  const std::vector<FusionBox> full = {
      {200.0f, 120.0f, 260.0f, 180.0f, 0.60f, 39},
  };
  const std::vector<FusionBox> crop = {
      {60.0f, 42.0f, 118.0f, 98.0f, 0.80f, 39},
  };
  const CropRegion roi{144, 81, 352, 198};
  const auto fused = FuseDualScaleBoxes(full, crop, roi, 0.45f);
  ASSERT_EQ(fused.size(), 1U);
  EXPECT_GT(fused[0].score, 0.80f);
  EXPECT_LE(fused[0].score, 0.99f);
  // Weighted average between 200 (w=0.6) and 204 (w=0.8) = 202.286
  EXPECT_NEAR(fused[0].x0, (0.60f * 200.0f + 0.80f * 204.0f) / 1.40f, 1e-3f);
}

TEST(DualScaleFusion, PreservesFullBoxGeometryWhenCropBoxTouchesCropEdge) {
  const std::vector<FusionBox> full = {
      {100.0f, 90.0f, 260.0f, 200.0f, 0.82f, 56},
  };
  // Crop box clipped at left edge x0=0
  const std::vector<FusionBox> crop = {
      {0.0f, 9.0f, 116.0f, 119.0f, 0.78f, 56},
  };
  const CropRegion roi{144, 81, 352, 198};
  const auto fused = FuseDualScaleBoxes(full, crop, roi, 0.45f);
  ASSERT_EQ(fused.size(), 1U);
  EXPECT_NEAR(fused[0].x0, 100.0f, 1e-4f);
  EXPECT_NEAR(fused[0].x1, 260.0f, 1e-4f);
  EXPECT_GT(fused[0].score, 0.82f);
}

TEST(MultiScaleFusion, DeduplicatesSmallObjectDetectedInBothLeftAndRightOverlapTiles) {
  // Small central object missed by full frame, detected by both Left [0..368] and Right [272..640].
  const std::vector<FusionBox> full = {};
  std::vector<TileDetections> tiles(2);
  tiles[0].crop = CropRegion{0, 60, 368, 240};
  tiles[0].boxes = {{300.0f, 100.0f, 320.0f, 120.0f, 0.40f, 39}};
  tiles[1].crop = CropRegion{272, 60, 368, 240};
  tiles[1].boxes = {{30.0f, 102.0f, 50.0f, 122.0f, 0.60f, 39}};

  const auto fused = FuseMultiScaleBoxes(full, tiles, 640, 360, 0.45f);
  ASSERT_EQ(fused.size(), 1U);
  EXPECT_EQ(fused[0].class_id, 39);
  EXPECT_GT(fused[0].score, 0.60f);
  // Weighted average between x0=300 (w=0.4) and x0=302 (w=0.6) -> 301.2
  EXPECT_NEAR(fused[0].x0, 301.2f, 1e-3f);
}

TEST(MultiScaleFusion, ThreeWayWbfAveragesFullLeftAndRightWithoutSelfMerging) {
  const std::vector<FusionBox> full = {
      {300.0f, 160.0f, 340.0f, 200.0f, 0.50f, 41},
  };
  std::vector<TileDetections> tiles(2);
  tiles[0].crop = CropRegion{0, 60, 368, 240};
  tiles[0].boxes = {
      {302.0f, 100.0f, 342.0f, 140.0f, 0.70f, 41},
      {20.0f, 80.0f, 50.0f, 110.0f, 0.65f, 64},  // Unique left-side small object
  };
  tiles[1].crop = CropRegion{272, 60, 368, 240};
  tiles[1].boxes = {
      {32.0f, 100.0f, 72.0f, 140.0f, 0.80f, 41},
      {310.0f, 90.0f, 340.0f, 120.0f, 0.55f, 67},  // Unique right-side small object
  };

  const auto fused = FuseMultiScaleBoxes(full, tiles, 640, 360, 0.45f);
  ASSERT_EQ(fused.size(), 3U);
  EXPECT_EQ(fused[0].class_id, 41);
  // Exact 3-way weighted average of x0: (0.5*300 + 0.7*302 + 0.8*304) / 2.0 = 302.3
  EXPECT_NEAR(fused[0].x0, (0.50f * 300.0f + 0.70f * 302.0f + 0.80f * 304.0f) / 2.00f, 1e-3f);
  EXPECT_GT(fused[0].score, 0.80f);
}

TEST(MultiScaleFusion, OuterImageBorderIsNotTreatedAsInteriorClip) {
  // Object touching x=0 of full frame AND x=0 of left tile should WBF-average, not skip geometry.
  const std::vector<FusionBox> full = {
      {0.0f, 140.0f, 40.0f, 180.0f, 0.50f, 56},
  };
  std::vector<TileDetections> tiles(1);
  tiles[0].crop = CropRegion{0, 60, 368, 240};
  tiles[0].boxes = {{0.0f, 80.0f, 44.0f, 180.0f - 60.0f, 0.90f, 56}};

  const auto fused = FuseMultiScaleBoxes(full, tiles, 640, 360, 0.45f);
  ASSERT_EQ(fused.size(), 1U);
  EXPECT_NEAR(fused[0].x1, (0.50f * 40.0f + 0.90f * 44.0f) / 1.40f, 1e-3f);
}

}  // namespace
}  // namespace umeonigiri_vision
