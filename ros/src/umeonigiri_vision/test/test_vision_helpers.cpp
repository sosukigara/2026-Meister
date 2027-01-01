// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "umeonigiri_vision/coord_transform.hpp"
#include "umeonigiri_vision/ros_parameter.hpp"

namespace umeonigiri_vision {
namespace {

TEST(VisionHelpersTest, DefaultCoordExtentPreserves320x240BoxPixels) {
  const CoordScale default_scale = ComputeCoordScale(0, 0, 320, 240);
  EXPECT_DOUBLE_EQ(default_scale.sx, 1.0);
  EXPECT_DOUBLE_EQ(default_scale.sy, 1.0);
  const double x0 = 10.0 * default_scale.sx;
  const double x1 = 200.0 * default_scale.sx;
  const double y0 = 20.0 * default_scale.sy;
  const double y1 = 180.0 * default_scale.sy;
  EXPECT_DOUBLE_EQ(x0, 10.0);
  EXPECT_DOUBLE_EQ(x1, 200.0);
  EXPECT_DOUBLE_EQ(y0, 20.0);
  EXPECT_DOUBLE_EQ(y1, 180.0);

  const CoordScale calibrated = ComputeCoordScale(640, 360, 1280, 720);
  EXPECT_DOUBLE_EQ(calibrated.sx, 0.5);
  EXPECT_DOUBLE_EQ(calibrated.sy, 0.5);
}

TEST(VisionHelpersTest, DeclareOrGetParameterIsSafeOnRetry) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("vision_parameter_retry_test");
  const int first = DeclareOrGetParameter<int>(node, "coord_width", 0);
  EXPECT_EQ(first, 0);
  const int retry = DeclareOrGetParameter<int>(node, "coord_width", 640);
  EXPECT_EQ(retry, 0);

  const double predeclared = node->declare_parameter<double>("predeclared_value", 0.25);
  EXPECT_DOUBLE_EQ(predeclared, 0.25);
  EXPECT_DOUBLE_EQ(
    DeclareOrGetParameter<double>(node, "predeclared_value", 0.9), 0.25);
}

}  // namespace
}  // namespace umeonigiri_vision
