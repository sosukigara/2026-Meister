// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "umeonigiri_lidar/point_transform.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

namespace umeonigiri_lidar {

struct D500NodeConfig {
  std::string port{"/dev/ttyUSB1"};
  int baudrate{230400};
  std::string frame_id{"lidar_link"};
  std::string topic_name{"/scan"};
  std::string odom_topic{"/odom"};
  std::string imu_topic{"/imu/data"};
  double range_min{0.12};
  double range_max{12.0};
  double scan_frequency{10.0};
  double serial_latency_ms{3.0};
  bool clockwise{true};
  double angle_offset_deg{0.0};
  int bins{720};
  double lidar_offset_x{-0.0577};
  double lidar_offset_y{0.0};
  bool mask_box_enabled{false};
  double mask_box_min_x{-0.336};
  double mask_box_max_x{0.452};
  double mask_box_min_y{-0.224};
  double mask_box_max_y{0.224};
  ScanFilterConfig filter_cfg{};
  PointTransformConfig transform_cfg{};
};

inline D500NodeConfig LoadD500NodeConfig(rclcpp::Node& node) {
  D500NodeConfig c;
  auto& p = c.filter_cfg;
  c.port = node.declare_parameter<std::string>("port", "/dev/ttyUSB1");
  c.baudrate = node.declare_parameter<int>("baudrate", 230400);
  c.frame_id = node.declare_parameter<std::string>("frame_id", "lidar_link");
  c.topic_name = node.declare_parameter<std::string>("topic_name", "/scan");
  c.odom_topic = node.declare_parameter<std::string>("odom_topic", "/odom");
  c.imu_topic = node.declare_parameter<std::string>("imu_topic", "/imu/data");
  c.range_min = node.declare_parameter<double>("range_min", 0.12);
  c.range_max = node.declare_parameter<double>("range_max", 12.0);
  c.scan_frequency = node.declare_parameter<double>("scan_frequency", 10.0);
  c.serial_latency_ms = node.declare_parameter<double>("serial_latency_ms", 3.0);
  c.clockwise = node.declare_parameter<bool>("clockwise", true);
  c.angle_offset_deg = node.declare_parameter<double>("angle_offset_deg", 0.0);
  c.bins = node.declare_parameter<int>("bins", 720);
  p.speckle_filter_enabled = node.declare_parameter<bool>("speckle_filter_enabled", true);
  p.speckle_max_neighbor_diff_m = static_cast<float>(
      node.declare_parameter<double>("speckle_max_neighbor_diff", 0.25));
  p.deskew_enabled = node.declare_parameter<bool>("deskew_enabled", true);
  p.deskew_min_wz_rad_s = node.declare_parameter<double>("deskew_min_wz", 0.05);
  p.deskew_min_vx_mps = node.declare_parameter<double>("deskew_min_vx", 0.02);
  p.deskew_sign = node.declare_parameter<double>("deskew_sign", 1.0);
  p.min_intensity = node.declare_parameter<int>("min_intensity", 15);
  p.tilt_compensation_enabled = node.declare_parameter<bool>("tilt_compensation_enabled", false);
  p.max_tilt_rad = node.declare_parameter<double>("max_tilt_rad", 0.25);
  c.lidar_offset_x = node.declare_parameter<double>("lidar_offset_x", -0.0577);
  c.lidar_offset_y = node.declare_parameter<double>("lidar_offset_y", 0.0);
  if (!std::isfinite(c.lidar_offset_x)) c.lidar_offset_x = 0.0;
  if (!std::isfinite(c.lidar_offset_y)) c.lidar_offset_y = 0.0;
  c.mask_box_enabled = node.declare_parameter<bool>("mask_box_enabled", false);
  c.mask_box_min_x = node.declare_parameter<double>("mask_box_min_x", -0.336);
  c.mask_box_max_x = node.declare_parameter<double>("mask_box_max_x", 0.452);
  c.mask_box_min_y = node.declare_parameter<double>("mask_box_min_y", -0.224);
  c.mask_box_max_y = node.declare_parameter<double>("mask_box_max_y", 0.224);
  if (!std::isfinite(c.mask_box_min_x) || !std::isfinite(c.mask_box_max_x) ||
      !std::isfinite(c.mask_box_min_y) || !std::isfinite(c.mask_box_max_y) ||
      c.mask_box_min_x >= c.mask_box_max_x || c.mask_box_min_y >= c.mask_box_max_y) {
    c.mask_box_enabled = false;
  }
  c.filter_cfg = SanitizeScanFilterConfig(c.filter_cfg);
  if (c.bins < 90 || c.bins > 7200) {
    RCLCPP_WARN(node.get_logger(), "Invalid bins=%d; falling back to 360", c.bins);
    c.bins = 360;
  }
  if (!std::isfinite(c.scan_frequency) || c.scan_frequency <= 0.0) {
    RCLCPP_WARN(node.get_logger(), "Invalid scan_frequency=%.3f; falling back to 10.0 Hz",
                c.scan_frequency);
    c.scan_frequency = 10.0;
  } else {
    c.scan_frequency = std::clamp(c.scan_frequency, 0.5, 100.0);
  }
  if (!std::isfinite(c.range_min) || c.range_min < 0.0) c.range_min = 0.12;
  if (!std::isfinite(c.range_max) || c.range_max <= c.range_min) {
    c.range_max = std::max(12.0, c.range_min + 1.0);
  }
  if (!std::isfinite(c.angle_offset_deg)) c.angle_offset_deg = 0.0;
  if (!std::isfinite(c.serial_latency_ms) || c.serial_latency_ms < 0.0) {
    c.serial_latency_ms = 0.0;
  } else {
    c.serial_latency_ms = std::min(c.serial_latency_ms, 100.0);
  }
  c.transform_cfg.filter = c.filter_cfg;
  c.transform_cfg.bins = c.bins;
  c.transform_cfg.range_min = c.range_min;
  c.transform_cfg.range_max = c.range_max;
  c.transform_cfg.clockwise = c.clockwise;
  c.transform_cfg.angle_offset_deg = c.angle_offset_deg;
  c.transform_cfg.mask_box_enabled = c.mask_box_enabled;
  c.transform_cfg.mask_box_min_x = c.mask_box_min_x;
  c.transform_cfg.mask_box_max_x = c.mask_box_max_x;
  c.transform_cfg.mask_box_min_y = c.mask_box_min_y;
  c.transform_cfg.mask_box_max_y = c.mask_box_max_y;
  return c;
}

}  // namespace umeonigiri_lidar
