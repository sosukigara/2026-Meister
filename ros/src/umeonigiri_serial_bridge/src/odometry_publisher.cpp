#include "umeonigiri_serial_bridge/odometry_publisher.hpp"

#include <cmath>
#include <memory>
#include <utility>

#include <geometry_msgs/msg/transform_stamped.hpp>

namespace umeonigiri_serial_bridge {

OdometryPublisher::OdometryPublisher(rclcpp::Node& node, const OdometryConfig& config,
                                     bool publish_odom, bool publish_tf,
                                     std::string odom_frame_id,
                                     std::string base_frame_id,
                                     double idle_odom_rate_hz)
    : node_(node),
      odometry_(config),
      publish_odom_(publish_odom),
      publish_tf_(publish_tf),
      idle_odom_rate_hz_(idle_odom_rate_hz),
      odom_frame_id_(std::move(odom_frame_id)),
      base_frame_id_(std::move(base_frame_id)) {
  if (publish_odom_) {
    odom_pub_ = node_.create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
  }
  if (publish_tf_) {
    tf_pub_ = node_.create_publisher<tf2_msgs::msg::TFMessage>("/tf", 20);
  }
}

void OdometryPublisher::UpdateTwistCommand(double vx, double wz, double now_s) {
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_.UpdateTwistCommand(vx, wz, now_s);
}

void OdometryPublisher::UpdateWheelFeedback(const Feedback& fb, double now_s) {
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_.UpdateWheelFeedback(fb, now_s);
}

void OdometryPublisher::UpdateWheelVelocitiesMps(
    const std::array<double, 6>& wheel_mps, double now_s) {
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_.UpdateWheelVelocitiesMps(wheel_mps, now_s);
}

void OdometryPublisher::UpdateImuReport(const ImuReport& imu, double now_s) {
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_.UpdateImuReport(imu, now_s);
}

void OdometryPublisher::UpdateImuSample(double raw_yaw_rad, double gyro_z_rad_s, double now_s,
                                        double pitch_rad, double roll_rad) {
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_.UpdateImuSample(raw_yaw_rad, gyro_z_rad_s, now_s, pitch_rad, roll_rad);
}

void OdometryPublisher::UpdateSteerAnglesRad(const std::array<double, 4>& delta_rad,
                                             double now_s) {
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_.UpdateSteerAnglesRad(delta_rad, now_s);
}

void OdometryPublisher::StepAndPublish(double now_s) {
  const rclcpp::Time stamp = node_.now();
  OdometryState st{};
  OdometryConfig cfg{};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    st = odometry_.Step(now_s);
    cfg = odometry_.config();
  }

  // Idle throttling: when the robot has been stationary for >= 0.5 s, publish at the
  // lower idle rate to save CPU while preserving TF freshness (tolerance >= 0.15 s).
  const bool idle_now = std::abs(st.vx) < 1e-4 && std::abs(st.wz) < 1e-4;
  if (!idle_now || last_active_now_s_ < 0.0) {
    last_active_now_s_ = now_s;
  }
  if (idle_odom_rate_hz_ > 0.0 && idle_now && now_s - last_active_now_s_ >= 0.5) {
    const double idle_period = 1.0 / idle_odom_rate_hz_;
    // Allow 8% timer-jitter margin so a 50 Hz timer never skips an extra tick on idle throttles.
    if (last_publish_now_s_ >= 0.0 && now_s - last_publish_now_s_ < idle_period * 0.92) {
      return;
    }
  }
  last_publish_now_s_ = now_s;

  if (publish_tf_ && tf_pub_) {
    auto tf_msg = std::make_unique<tf2_msgs::msg::TFMessage>();
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = odom_frame_id_;
    t.child_frame_id = base_frame_id_;
    t.transform.translation.x = st.x;
    t.transform.translation.y = st.y;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = st.qz;
    t.transform.rotation.w = st.qw;
    tf_msg->transforms.push_back(std::move(t));
    tf_pub_->publish(std::move(tf_msg));
  }

  if (publish_odom_ && odom_pub_) {
    auto odom = std::make_unique<nav_msgs::msg::Odometry>();
    odom->header.stamp = stamp;
    odom->header.frame_id = odom_frame_id_;
    odom->child_frame_id = base_frame_id_;
    odom->pose.pose.position.x = st.x;
    odom->pose.pose.position.y = st.y;
    odom->pose.pose.position.z = 0.0;
    odom->pose.pose.orientation.x = 0.0;
    odom->pose.pose.orientation.y = 0.0;
    odom->pose.pose.orientation.z = st.qz;
    odom->pose.pose.orientation.w = st.qw;
    // Inflate translational covariance during open-loop fallback and active wheel slip,
    // while keeping yaw tight when IMU is fresh.
    const double base_cov_scale = st.using_encoder_feedback ? 1.0 : 4.0;
    const double cov_scale = base_cov_scale * std::max(1.0, st.slip_cov_scale);
    const double yaw_cov_scale = st.using_imu_yaw ? 1.0 : base_cov_scale;
    double cov_xx = 0.0;
    double cov_xy = 0.0;
    double cov_yy = 0.0;
    ComputeRotatedPoseCovariance(st.yaw, cfg.pose_cov_xy * cov_scale,
                                 cfg.pose_cov_xy_lateral * cov_scale,
                                 cov_xx, cov_xy, cov_yy);
    odom->pose.covariance[0] = cov_xx;
    odom->pose.covariance[1] = cov_xy;
    odom->pose.covariance[6] = cov_xy;
    odom->pose.covariance[7] = cov_yy;
    odom->pose.covariance[14] = 1e-6;
    odom->pose.covariance[21] = 1e-6;
    odom->pose.covariance[28] = 1e-6;
    odom->pose.covariance[35] = cfg.pose_cov_yaw * yaw_cov_scale;

    odom->twist.twist.linear.x = st.vx;
    odom->twist.twist.linear.y = st.vy;
    odom->twist.twist.angular.z = st.wz;
    odom->twist.covariance[0] = cfg.twist_cov_vx * cov_scale;
    odom->twist.covariance[7] = 1e-6;
    odom->twist.covariance[14] = 1e-6;
    odom->twist.covariance[21] = 1e-6;
    odom->twist.covariance[28] = 1e-6;
    odom->twist.covariance[35] = cfg.twist_cov_wz * yaw_cov_scale;
    odom_pub_->publish(std::move(odom));
  }
  degraded_flags_.store(st.degraded_flags, std::memory_order_relaxed);
}

}  // namespace umeonigiri_serial_bridge
