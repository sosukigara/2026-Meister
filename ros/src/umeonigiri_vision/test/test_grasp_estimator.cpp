#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_vision/grasp_estimator.hpp"

namespace umeonigiri_vision
{
namespace
{

TEST(GraspEstimatorTest, ExtractsColoredObjectAgainstFlatBackground)
{
  cv::Mat img(160, 200, CV_8UC3, cv::Scalar(190, 190, 190));
  cv::RotatedRect expected(cv::Point2f(100.0F, 80.0F), cv::Size2f(70.0F, 28.0F), 25.0F);
  cv::Point2f pts[4];
  expected.points(pts);
  std::vector<cv::Point> poly;
  for (int i = 0; i < 4; ++i) {
    poly.emplace_back(static_cast<int>(std::lround(pts[i].x)), static_cast<int>(std::lround(pts[i].y)));
  }
  // Distinct chromatic object (reddish) so Lab border separation excels.
  cv::fillConvexPoly(img, poly, cv::Scalar(40, 50, 210));

  YoloBox box{40.0F, 20.0F, 160.0F, 140.0F, 0.9F, 0};
  GraspTarget target{};
  ASSERT_TRUE(ComputeGrasp(img, box, target));
  EXPECT_NEAR(target.center.x, 100.0F, 4.0F);
  EXPECT_NEAR(target.center.y, 80.0F, 4.0F);
  EXPECT_NEAR(target.size.width, 70.0F, 6.0F);
  EXPECT_NEAR(target.angle_deg, 25.0F, 6.0F);
}

TEST(GraspEstimatorTest, PeriodicAngleSmootherPreventsPlusMinus90Flip)
{
  GraspPoseSmoother smoother(0.5F, 50.0F);
  GraspTarget t1{};
  t1.center = cv::Point2f(100.0F, 100.0F);
  t1.size = cv::Size2f(40.0F, 20.0F);
  t1.angle_deg = 89.0F;
  auto o1 = smoother.Update(t1);
  EXPECT_NEAR(o1.angle_deg, 89.0F, 1e-3F);

  GraspTarget t2 = t1;
  t2.angle_deg = -89.0F;
  auto o2 = smoother.Update(t2);
  // Midpoint between +89 and -89 on the 180-deg circle is +/-90, never 0!
  EXPECT_GT(std::abs(o2.angle_deg), 85.0F);
}

TEST(GraspEstimatorTest, VerticalObjectRotatedRectMatchesVerticalOrientation)
{
  cv::Mat img(180, 180, CV_8UC3, cv::Scalar(180, 180, 180));
  // Draw vertical bar: width=30, height=90
  cv::rectangle(img, cv::Rect(75, 45, 30, 90), cv::Scalar(30, 30, 200), cv::FILLED);
  YoloBox box{55.0F, 25.0F, 125.0F, 155.0F, 0.9F, 67};
  GraspTarget target{};
  ASSERT_TRUE(ComputeGrasp(img, box, target));
  EXPECT_NEAR(target.size.width, 90.0F, 6.0F);
  EXPECT_NEAR(target.size.height, 30.0F, 6.0F);
  EXPECT_GT(std::abs(target.angle_deg), 80.0F);
  const cv::Rect bbox = target.rect.boundingRect();
  EXPECT_GT(bbox.height, bbox.width * 2);
}

TEST(GraspEstimatorTest, SmootherResetsImmediatelyOnTargetClassOrSizeSwitch)
{
  GraspPoseSmoother smoother(0.25F, 50.0F);
  GraspTarget t1{};
  t1.center = cv::Point2f(100.0F, 100.0F);
  t1.size = cv::Size2f(80.0F, 30.0F);
  t1.angle_deg = 0.0F;
  smoother.Update(t1, 66);

  // Switch class to vertical cell phone (67) -> must snap immediately without dragging angle
  GraspTarget t2 = t1;
  t2.angle_deg = 85.0F;
  auto o2 = smoother.Update(t2, 67);
  EXPECT_NEAR(o2.angle_deg, 85.0F, 1e-3F);

  // Same class but sudden 2x size jump -> must reset immediately
  GraspTarget t3 = t2;
  t3.size = cv::Size2f(180.0F, 70.0F);
  t3.angle_deg = -40.0F;
  auto o3 = smoother.Update(t3, 67);
  EXPECT_NEAR(o3.angle_deg, -40.0F, 1e-3F);
}

TEST(GraspEstimatorTest, LShapedObjectCentroidShiftsTowardSolidMaterial)
{
  cv::Mat mask(140, 140, CV_8UC1, cv::Scalar(0));
  // Heavy vertical leg on left + thin horizontal arm at bottom
  cv::rectangle(mask, cv::Rect(20, 20, 35, 100), cv::Scalar(255), cv::FILLED);
  cv::rectangle(mask, cv::Rect(20, 95, 95, 25), cv::Scalar(255), cv::FILLED);
  GraspTarget target{};
  ASSERT_TRUE(ExtractBestGraspFromMask(mask, 0, 0, static_cast<float>(mask.total()), target));
  // MinAreaRect center is around (67.5, 70); moment centroid pulls strongly left & down.
  EXPECT_LT(target.center.x, 58.0F);
  EXPECT_GT(target.center.y, 75.0F);
}

TEST(GraspEstimatorTest, MultiGraspPoseSmootherTracksMultipleObjectsIndependently)
{
  MultiGraspPoseSmoother smoother(0.5F, 40.0F, 3);
  std::vector<YoloBox> boxes = {
    {10.0F, 10.0F, 60.0F, 90.0F, 0.9F, 67},
    {200.0F, 50.0F, 320.0F, 120.0F, 0.85F, 66},
  };
  std::vector<GraspTarget> g1(2);
  g1[0].center = cv::Point2f(35.0F, 50.0F);
  g1[0].size = cv::Size2f(80.0F, 35.0F);
  g1[0].angle_deg = 89.0F;
  g1[1].center = cv::Point2f(260.0F, 85.0F);
  g1[1].size = cv::Size2f(110.0F, 60.0F);
  g1[1].angle_deg = 10.0F;
  std::vector<char> valid = {1, 1};
  smoother.SmoothAll(boxes, g1, valid);

  std::vector<GraspTarget> g2 = g1;
  g2[0].angle_deg = -89.0F;  // crosses +-90 deg boundary
  g2[1].angle_deg = 20.0F;
  smoother.SmoothAll(boxes, g2, valid);

  EXPECT_GT(std::abs(g2[0].angle_deg), 85.0F);
  // Stationary object uses damped angular gain (ang_a=0.15): 10 -> ~11.5 deg.
  EXPECT_NEAR(g2[1].angle_deg, 11.5F, 1.0F);
}

TEST(GraspEstimatorTest, AdaptiveDeadzoneSmootherDampsSmallCenterJitter)
{
  GraspPoseSmoother smoother(0.50F, 40.0F);
  GraspTarget t1{};
  t1.center = cv::Point2f(100.0F, 100.0F);
  t1.size = cv::Size2f(60.0F, 30.0F);
  t1.angle_deg = 20.0F;
  smoother.Update(t1, 67);

  GraspTarget t2 = t1;
  t2.center = cv::Point2f(102.0F, 100.0F);
  auto o2 = smoother.Update(t2, 67);
  // Effective gain for 2px jitter should be well below nominal 0.50 (so shift < 0.7px).
  EXPECT_LT(o2.center.x - 100.0F, 0.7F);
}

TEST(GraspEstimatorTest, RejectsTinyOrNaNRoi)
{
  cv::Mat img(100, 100, CV_8UC3, cv::Scalar(120, 120, 120));
  GraspTarget target{};
  EXPECT_FALSE(ComputeGrasp(img, YoloBox{10.0F, 10.0F, 15.0F, 15.0F, 0.9F, 0}, target));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(ComputeGrasp(img, YoloBox{nan, 10.0F, 80.0F, 80.0F, 0.9F, 0}, target));
}
TEST(GraspEstimatorTest, LowAlphaAngularGainDoesNotDecreaseWithMotion)
{
  GraspPoseSmoother stationary(0.10F, 100.0F);
  GraspPoseSmoother moving(0.10F, 100.0F);
  GraspTarget initial{};
  initial.center = cv::Point2f(20.0F, 20.0F);
  initial.size = cv::Size2f(50.0F, 20.0F);
  initial.angle_deg = 0.0F;
  stationary.Update(initial);
  moving.Update(initial);

  GraspTarget still = initial;
  still.angle_deg = 30.0F;
  const auto stationary_out = stationary.Update(still);
  GraspTarget displaced = still;
  displaced.center.x += 6.0F;
  const auto moving_out = moving.Update(displaced);
  EXPECT_GE(std::abs(moving_out.angle_deg), std::abs(stationary_out.angle_deg));
}

}  // namespace
}  // namespace umeonigiri_vision
