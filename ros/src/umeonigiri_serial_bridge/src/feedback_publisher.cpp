#include "umeonigiri_serial_bridge/feedback_publisher.hpp"

#include <cmath>
#include <memory>
#include <utility>

namespace umeonigiri_serial_bridge {

FeedbackPublisher::FeedbackPublisher(rclcpp::Node& node, const std::string& imu_topic)
    : node_(node) {
  state_pub_ = node_.create_publisher<std_msgs::msg::Int16MultiArray>("/esp32/state", 10);
  imu_pub_ = node_.create_publisher<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS());
  arm_fb_pub_ = node_.create_publisher<std_msgs::msg::Int16MultiArray>("/arm_joint_feedback", 10);
  steer_fb_pub_ = node_.create_publisher<std_msgs::msg::Int16MultiArray>("/esp32/steer_angles", 10);
  servo_health_pub_ =
      node_.create_publisher<std_msgs::msg::Int16MultiArray>("/esp32/servo_health", 10);
}

void FeedbackPublisher::PublishState(const Feedback& feedback) {
  if (!state_pub_ || state_pub_->get_subscription_count() == 0) {
    return;
  }
  auto msg = std::make_unique<std_msgs::msg::Int16MultiArray>();
  // [encoders(6)][stateFlags][errorFlags][estopReason][lastRxSeq][rxCrcErr][busErrCnt]
  // [uptime_ms low16][uptime_ms high16]
  msg->data.reserve(feedback.encoders.size() + 8);
  for (int16_t encoder : feedback.encoders) {
    msg->data.push_back(encoder);
  }
  msg->data.push_back(static_cast<int16_t>(feedback.state));
  msg->data.push_back(static_cast<int16_t>(feedback.error_flags));
  msg->data.push_back(static_cast<int16_t>(feedback.estop_reason));
  msg->data.push_back(static_cast<int16_t>(feedback.last_rx_seq));
  msg->data.push_back(static_cast<int16_t>(feedback.rx_crc_err));
  msg->data.push_back(static_cast<int16_t>(feedback.bus_err_cnt));
  msg->data.push_back(static_cast<int16_t>(feedback.uptime_ms & 0xFFFFu));
  msg->data.push_back(static_cast<int16_t>((feedback.uptime_ms >> 16) & 0xFFFFu));
  state_pub_->publish(std::move(msg));
}

void FeedbackPublisher::PublishImu(const ImuReport& imu) {
  auto msg = std::make_unique<sensor_msgs::msg::Imu>();
  msg->header.stamp = node_.now();
  msg->header.frame_id = "imu_link";
  // Intrinsic ZYX Euler (0.1 deg) -> quaternion (REP-103)
  constexpr double kHalfDegToRad = M_PI / 3600.0;
  const double hy = static_cast<double>(imu.yaw_tenths) * kHalfDegToRad;
  const double hp = static_cast<double>(imu.pitch_tenths) * kHalfDegToRad;
  const double hr = static_cast<double>(imu.roll_tenths) * kHalfDegToRad;
  const double cy = std::cos(hy), sy = std::sin(hy);
  const double cp = std::cos(hp), sp = std::sin(hp);
  const double cr = std::cos(hr), sr = std::sin(hr);
  msg->orientation.w = cr * cp * cy + sr * sp * sy;
  msg->orientation.x = sr * cp * cy - cr * sp * sy;
  msg->orientation.y = cr * sp * cy + sr * cp * sy;
  msg->orientation.z = cr * cp * sy - sr * sp * cy;
  msg->orientation_covariance = {
      0.005, 0.0, 0.0,
      0.0, 0.005, 0.0,
      0.0, 0.0, 0.0015};
  // -1 marks angular velocity and linear acceleration as unavailable.
  msg->angular_velocity_covariance[0] = -1.0;
  msg->linear_acceleration_covariance[0] = -1.0;
  imu_pub_->publish(std::move(msg));
}

void FeedbackPublisher::PublishArmFeedback(const ArmFeedback& arm_fb) {
  if (!arm_fb_pub_ || arm_fb_pub_->get_subscription_count() == 0) {
    return;
  }
  auto msg = std::make_unique<std_msgs::msg::Int16MultiArray>();
  msg->data.assign(arm_fb.angles_tenths.begin(), arm_fb.angles_tenths.end());
  arm_fb_pub_->publish(std::move(msg));
}

void FeedbackPublisher::PublishSteerFeedback(const SteerFeedback& steer_fb) {
  if (!steer_fb_pub_ || steer_fb_pub_->get_subscription_count() == 0) {
    return;
  }
  auto msg = std::make_unique<std_msgs::msg::Int16MultiArray>();
  msg->data.assign(steer_fb.angles_tenths.begin(), steer_fb.angles_tenths.end());
  steer_fb_pub_->publish(std::move(msg));
}

void FeedbackPublisher::PublishServoHealth(const ServoHealth& h) {
  if (!servo_health_pub_ || servo_health_pub_->get_subscription_count() == 0) {
    return;
  }
  auto msg = std::make_unique<std_msgs::msg::Int16MultiArray>();
  msg->data = {static_cast<int16_t>(h.servo_id), h.pos_tenths, h.load_permille,
               static_cast<int16_t>(h.volt_dv), static_cast<int16_t>(h.temp_c),
               static_cast<int16_t>(h.hw_error)};
  servo_health_pub_->publish(std::move(msg));
}

}  // namespace umeonigiri_serial_bridge
