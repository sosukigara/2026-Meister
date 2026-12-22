#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "umeonigiri_serial_bridge/ackermann_imu_odometry.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

/// Thread-safe ROS wrapper around AckermannImuOdometry.
class OdometryPublisher {
 public:
  OdometryPublisher(rclcpp::Node& node, const OdometryConfig& config, bool publish_odom,
                    bool publish_tf, std::string odom_frame_id,
                    std::string base_frame_id, double idle_odom_rate_hz = 0.0);

  void UpdateTwistCommand(double vx, double wz, double now_s);
  void UpdateWheelFeedback(const Feedback& fb, double now_s);
  void UpdateWheelVelocitiesMps(const std::array<double, 6>& wheel_mps, double now_s);
  void UpdateImuReport(const ImuReport& imu, double now_s);
  void UpdateImuSample(double raw_yaw_rad, double gyro_z_rad_s, double now_s,
                       double pitch_rad = std::numeric_limits<double>::quiet_NaN(),
                       double roll_rad = std::numeric_limits<double>::quiet_NaN());
  void UpdateSteerAnglesRad(const std::array<double, 4>& delta_rad, double now_s);
  uint8_t DegradedFlags() const { return degraded_flags_.load(std::memory_order_relaxed); }

  /// Integrate one step and publish /odom and /tf; now_s is monotonic [s].
  void StepAndPublish(double now_s);

 private:
  rclcpp::Node& node_;
  std::mutex mutex_;
  AckermannImuOdometry odometry_;
  bool publish_odom_;
  bool publish_tf_;
  double idle_odom_rate_hz_{0.0};
  double last_active_now_s_{-1.0};
  double last_publish_now_s_{-1.0};
  std::atomic<uint8_t> degraded_flags_{0};
  std::string odom_frame_id_;
  std::string base_frame_id_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
};

}  // namespace umeonigiri_serial_bridge
