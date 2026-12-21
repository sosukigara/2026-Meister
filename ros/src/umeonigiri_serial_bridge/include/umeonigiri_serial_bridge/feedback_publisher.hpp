#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/int16_multi_array.hpp>

#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

class FeedbackPublisher {
 public:
  explicit FeedbackPublisher(rclcpp::Node& node, const std::string& imu_topic = "/imu/data");

  void PublishState(const Feedback& feedback);
  void PublishImu(const ImuReport& imu);
  void PublishArmFeedback(const ArmFeedback& arm_fb);
  void PublishSteerFeedback(const SteerFeedback& steer_fb);
  void PublishServoHealth(const ServoHealth& health);

 private:
  rclcpp::Node& node_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr arm_fb_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr steer_fb_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr servo_health_pub_;
};

}  // namespace umeonigiri_serial_bridge
