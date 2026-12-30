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

TEST(GraspEstimatorTest, RejectsTinyOrNaNRoi)
{
  cv::Mat img(100, 100, CV_8UC3, cv::Scalar(120, 120, 120));
  GraspTarget target{};
  EXPECT_FALSE(ComputeGrasp(img, YoloBox{10.0F, 10.0F, 15.0F, 15.0F, 0.9F, 0}, target));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(ComputeGrasp(img, YoloBox{nan, 10.0F, 80.0F, 80.0F, 0.9F, 0}, target));
}

}  // namespace
}  // namespace umeonigiri_vision
