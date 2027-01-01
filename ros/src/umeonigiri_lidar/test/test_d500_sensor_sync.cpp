// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <memory>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "umeonigiri_lidar/d500_sensor_sync.hpp"
#include "umeonigiri_lidar/motion_history_buffer.hpp"

namespace umeonigiri_lidar {
namespace {

TEST(D500SensorSyncTest, ImuDoesNotPushVelocityHistoryAndDisabledDeskewStaysInactive) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("d500_sensor_sync_test");

  ScanFilterConfig cfg{};
  cfg.tilt_compensation_enabled = true;
  cfg.deskew_enabled = true;
  MotionHistoryBuffer history;
  D500SensorSync sync(*node, cfg, "imu", "odom", history);

  sensor_msgs::msg::Imu imu;
  imu.orientation.w = 1.0;
  imu.header.stamp.sec = 1;
  sync.HandleImu(imu);

  MotionDeskewTable table;
  EXPECT_FALSE(history.BuildDeskewTable(1000000000LL, 0.1, 0.0, 0.0, 0.3, table));
  EXPECT_FALSE(table.active);

  nav_msgs::msg::Odometry odom;
  odom.twist.twist.linear.x = 0.5;
  odom.twist.twist.angular.z = 0.2;
  odom.header.stamp.sec = 1;
  sync.HandleOdom(odom);

  EXPECT_TRUE(history.BuildDeskewTable(1000000000LL, 0.1, 0.0, 0.0, 0.3, table));
  EXPECT_TRUE(table.active);

  ScanFilterConfig disabled_cfg{};
  disabled_cfg.deskew_enabled = false;
  MotionHistoryBuffer disabled_history;
  D500SensorSync disabled_sync(*node, disabled_cfg, "imu", "odom", disabled_history);
  disabled_sync.HandleOdom(odom);
  const auto [vx, wz] = disabled_sync.ActiveOdomVelocity();
  EXPECT_DOUBLE_EQ(vx, 0.0);
  EXPECT_DOUBLE_EQ(wz, 0.0);
  MotionDeskewTable disabled_table;
  EXPECT_FALSE(
    disabled_history.BuildDeskewTable(1000000000LL, 0.1, 0.0, 0.0, 0.3, disabled_table));
  EXPECT_FALSE(disabled_table.active);
}

}  // namespace
}  // namespace umeonigiri_lidar
