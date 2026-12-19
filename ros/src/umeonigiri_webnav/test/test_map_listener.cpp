// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/map_listener.hpp"
#include "test_grid.hpp"

namespace umeonigiri_webnav {
namespace {

using test::Grid;
using test::MakeGrid;

constexpr double kPi = 3.14159265358979323846;

geometry_msgs::msg::Quaternion YawOnly(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

TEST(YawOfTest, MatchesYawOnlyQuaternion) {
  EXPECT_NEAR(YawOf(YawOnly(0.0)), 0.0, 1e-12);
  EXPECT_NEAR(YawOf(YawOnly(kPi / 2.0)), kPi / 2.0, 1e-12);
  EXPECT_NEAR(YawOf(YawOnly(-kPi / 3.0)), -kPi / 3.0, 1e-12);
  EXPECT_NEAR(YawOf(YawOnly(kPi)), kPi, 1e-12);
}

TEST(ComposePoseTest, RotatesChildOriginByParentYaw) {
  const PlanarTransform composed = ComposePose({1.0, 2.0, kPi / 2.0}, {1.0, 0.0, 0.1});
  EXPECT_NEAR(composed.tx, 1.0, 1e-9);
  EXPECT_NEAR(composed.ty, 3.0, 1e-9);
  EXPECT_NEAR(composed.yaw, kPi / 2.0 + 0.1, 1e-12);
}

TEST(ComposePoseTest, IdentityParentKeepsChild) {
  const PlanarTransform composed = ComposePose({0.0, 0.0, 0.0}, {3.0, -4.0, 0.5});
  EXPECT_NEAR(composed.tx, 3.0, 1e-12);
  EXPECT_NEAR(composed.ty, -4.0, 1e-12);
  EXPECT_NEAR(composed.yaw, 0.5, 1e-12);
}

TEST(ComposePoseTest, HalfTurnParentMovesChildBehind) {
  const PlanarTransform composed = ComposePose({0.0, 0.0, kPi}, {1.0, 0.0, 0.0});
  EXPECT_NEAR(composed.tx, -1.0, 1e-9);
  EXPECT_NEAR(composed.ty, 0.0, 1e-9);
}

TEST(MetadataOfTest, FullMapWithoutCrop) {
  const nlohmann::json meta = MetadataOf(*MakeGrid(), std::nullopt);
  EXPECT_EQ(meta.size(), 4u);
  EXPECT_FLOAT_EQ(meta.at("resolution").get<double>(), 0.05);
  EXPECT_EQ(meta.at("width"), 32);
  EXPECT_EQ(meta.at("height"), 32);
  EXPECT_DOUBLE_EQ(meta.at("origin").at("x").get<double>(), -1.0);
  EXPECT_DOUBLE_EQ(meta.at("origin").at("y").get<double>(), -2.0);
}

TEST(MetadataOfTest, ShiftsOriginByCropOffset) {
  const nlohmann::json meta =
      MetadataOf(*MakeGrid(), CropBounds{/*r0=*/8, /*r1=*/13, /*c0=*/0, /*c1=*/32});
  EXPECT_EQ(meta.at("width"), 32);
  EXPECT_EQ(meta.at("height"), 5);
  EXPECT_DOUBLE_EQ(meta.at("origin").at("x").get<double>(), -1.0);
  EXPECT_NEAR(meta.at("origin").at("y").get<double>(), -1.6, 1e-6);
}

TEST(MetadataOfTest, ShiftsColumnOffsetToX) {
  auto grid = MakeGrid(20, -1, -1);
  for (int r = 5; r <= 10; ++r) {
    grid->data[static_cast<std::size_t>(r) * 20 + 3] = 100;
  }
  const nlohmann::json meta = MetadataOf(*grid, CropBounds{/*r0=*/3, /*r1=*/13, /*c0=*/1, /*c1=*/6});
  EXPECT_EQ(meta.at("width"), 5);
  EXPECT_EQ(meta.at("height"), 10);
  EXPECT_NEAR(meta.at("origin").at("x").get<double>(), -1.0 + 0.05, 1e-6);
  EXPECT_NEAR(meta.at("origin").at("y").get<double>(), -2.0 + 0.15, 1e-6);
}

TEST(DecimatePlanPointsTest, PreservesEndpointsFiltersSpacingAndTransformsOdom) {
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int i = 0; i <= 100; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.pose.position.x = i * 0.01;  // 0.00m .. 1.00m
    ps.pose.position.y = 0.25;
    path.poses.push_back(ps);
  }
  // Inject a non-finite pose to verify it is skipped.
  geometry_msgs::msg::PoseStamped bad;
  bad.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  bad.pose.position.y = 0.0;
  path.poses.insert(path.poses.begin() + 5, bad);

  const auto pts = DecimatePlanPoints(path, 0.10, 400);
  ASSERT_GE(pts.size(), 3u);
  EXPECT_LT(pts.size(), 20u);
  EXPECT_NEAR(pts.front().x, 0.0, 1e-9);
  EXPECT_NEAR(pts.back().x, 1.0, 1e-9);

  // Verify odom -> map transform when path is in odom frame.
  nav_msgs::msg::Path odom_path;
  odom_path.header.frame_id = "/odom";
  geometry_msgs::msg::PoseStamped p0, p1;
  p0.pose.position.x = 1.0;
  p0.pose.position.y = 0.0;
  p1.pose.position.x = 2.0;
  p1.pose.position.y = 0.0;
  odom_path.poses = {p0, p1};
  const auto transformed =
      DecimatePlanPoints(odom_path, 0.05, 400, PlanarTransform{1.0, 2.0, kPi / 2.0});
  ASSERT_EQ(transformed.size(), 2u);
  EXPECT_NEAR(transformed[0].x, 1.0, 1e-9);
  EXPECT_NEAR(transformed[0].y, 3.0, 1e-9);
  EXPECT_NEAR(transformed[1].x, 1.0, 1e-9);
  EXPECT_NEAR(transformed[1].y, 4.0, 1e-9);
}

}  // namespace
}  // namespace umeonigiri_webnav
