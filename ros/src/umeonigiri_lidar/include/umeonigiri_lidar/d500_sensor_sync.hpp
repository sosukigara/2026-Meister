// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <utility>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "umeonigiri_lidar/motion_history_buffer.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

namespace umeonigiri_lidar {

/// Owns /odom + /imu subscriptions and latest-sample cache feeding MotionHistoryBuffer.
class D500SensorSync {
 public:
  D500SensorSync(rclcpp::Node& node, const ScanFilterConfig& filter_cfg,
                 std::string imu_topic, std::string odom_topic, MotionHistoryBuffer& history)
      : node_(node),
        filter_cfg_(filter_cfg),
        imu_topic_(std::move(imu_topic)),
        odom_topic_(std::move(odom_topic)),
        history_(history) {}

  void SyncSubscriptions(bool connected) {
    if (connected) {
      if (filter_cfg_.tilt_compensation_enabled && !imu_topic_.empty() && !imu_sub_) {
        imu_sub_ = node_.create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
              if (msg->orientation_covariance[0] < 0.0 || msg->orientation_covariance[0] > 100.0 ||
                  msg->orientation_covariance[4] < 0.0 || msg->orientation_covariance[4] > 100.0) {
                return;
              }
              const auto& q = msg->orientation;
              if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
                  !std::isfinite(q.w)) {
                return;
              }
              const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
              if (norm_sq < 1e-12) return;
              const double inv_norm = 1.0 / std::sqrt(norm_sq);
              const double qx = q.x * inv_norm, qy = q.y * inv_norm;
              const double qz = q.z * inv_norm, qw = q.w * inv_norm;
              const double sinr = 2.0 * (qw * qx + qy * qz);
              const double cosr = 1.0 - 2.0 * (qx * qx + qy * qy);
              const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
              const double roll = std::atan2(sinr, cosr);
              const double pitch = std::asin(sinp);
              if (!std::isfinite(roll) || !std::isfinite(pitch)) return;
              const rclcpp::Time now_t = node_.now();
              const int64_t stamp_ns =
                  (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
                      ? rclcpp::Time(msg->header.stamp, now_t.get_clock_type()).nanoseconds()
                      : now_t.nanoseconds();
              {
                std::lock_guard<std::mutex> lock(imu_mutex_);
                latest_roll_ = roll;
                latest_pitch_ = pitch;
                latest_imu_ns_ = stamp_ns;
              }
              const auto [vx_hist, wz_hist] = ActiveOdomVelocity();
              history_.Push({stamp_ns, vx_hist, 0.0, wz_hist, roll, pitch});
            });
      }
      if (filter_cfg_.deskew_enabled && !odom_topic_.empty() && !odom_sub_) {
        odom_sub_ = node_.create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_, rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
              const double vx = msg->twist.twist.linear.x;
              const double wz = msg->twist.twist.angular.z;
              if (!std::isfinite(vx) || !std::isfinite(wz)) return;
              const rclcpp::Time now_t = node_.now();
              const int64_t stamp_ns =
                  (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
                      ? rclcpp::Time(msg->header.stamp, now_t.get_clock_type()).nanoseconds()
                      : now_t.nanoseconds();
              {
                std::lock_guard<std::mutex> lock(odom_mutex_);
                latest_vx_ = vx;
                latest_wz_ = wz;
                latest_odom_ns_ = stamp_ns;
              }
              const auto [roll_hist, pitch_hist] = LatestImuRollPitch();
              history_.Push({stamp_ns, vx, 0.0, wz, roll_hist, pitch_hist});
            });
      }
    } else {
      imu_sub_.reset();
      odom_sub_.reset();
    }
  }

  std::pair<double, double> ActiveOdomVelocity() const {
    if (!filter_cfg_.deskew_enabled) return {0.0, 0.0};
    double vx = 0.0, wz = 0.0;
    int64_t stamp_ns = 0;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      vx = latest_vx_;
      wz = latest_wz_;
      stamp_ns = latest_odom_ns_;
    }
    if (stamp_ns <= 0) return {0.0, 0.0};
    const int64_t age_ns = node_.now().nanoseconds() - stamp_ns;
    if (age_ns < 0 || age_ns > 300000000LL) return {0.0, 0.0};
    return {vx, wz};
  }

  std::pair<double, double> LatestImuRollPitch() const {
    double roll = 0.0, pitch = 0.0;
    int64_t stamp_ns = 0;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      roll = latest_roll_;
      pitch = latest_pitch_;
      stamp_ns = latest_imu_ns_;
    }
    if (stamp_ns <= 0) return {0.0, 0.0};
    const int64_t age_ns = node_.now().nanoseconds() - stamp_ns;
    if (age_ns < 0 || age_ns > 300000000LL) return {0.0, 0.0};
    return {roll, pitch};
  }

  void ClearLatest() {
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      latest_odom_ns_ = 0;
    }
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      latest_imu_ns_ = 0;
    }
  }

 private:
  rclcpp::Node& node_;
  ScanFilterConfig filter_cfg_;
  std::string imu_topic_;
  std::string odom_topic_;
  MotionHistoryBuffer& history_;
  mutable std::mutex odom_mutex_;
  double latest_vx_{0.0};
  double latest_wz_{0.0};
  int64_t latest_odom_ns_{0};
  mutable std::mutex imu_mutex_;
  double latest_roll_{0.0};
  double latest_pitch_{0.0};
  int64_t latest_imu_ns_{0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

}  // namespace umeonigiri_lidar
