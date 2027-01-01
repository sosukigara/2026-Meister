// SPDX-License-Identifier: MIT
/// Reactive active-servo stair-climbing suspension controller for position-controlled
/// rocker & bogie servos. Yields automatically when manual /chassis/suspension_cmd arrives.
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "umeonigiri_autonomy/active_suspension_core.hpp"

namespace {

constexpr const char* kAutoFrameId = "active_suspension_auto";
constexpr double kControlPeriodSec = 0.04;  // 25 Hz
constexpr double kCmdTimeoutSec = 0.5;
constexpr double kOdomTimeoutSec = 0.5;
constexpr double kImuTimeoutSec = 0.5;
constexpr std::array<const char*, 4> kJointNames = {{
    "rocker_left_joint",
    "rocker_right_joint",
    "bogie_left_joint",
    "bogie_right_joint",
}};

}  // namespace

namespace umeonigiri_autonomy {

class ActiveSuspensionControllerNode : public rclcpp::Node {
 public:
  explicit ActiveSuspensionControllerNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("active_suspension_controller", options) {
    umeonigiri_autonomy::ActiveSuspensionConfig cfg;
    cfg.enabled = declare_parameter<bool>("enabled", cfg.enabled);
    cfg.geometry_verified =
        declare_parameter<bool>("geometry_verified", cfg.geometry_verified);
    const std::vector<double> default_sign(cfg.axis_sign.begin(), cfg.axis_sign.end());
    const std::vector<double> axis_sign =
        declare_parameter<std::vector<double>>("axis_sign", default_sign);
    if (axis_sign.size() != 4) {
      throw std::invalid_argument("axis_sign must contain 4 values");
    }
    for (std::size_t i = 0; i < cfg.axis_sign.size(); ++i) {
      if (!std::isfinite(axis_sign[i])) {
        throw std::invalid_argument("axis_sign values must be finite");
      }
      cfg.axis_sign[i] = axis_sign[i];
    }
    auto finite_or = [](double v, double fallback) {
      return std::isfinite(v) ? v : fallback;
    };
    cfg.stall_trigger_sec = std::max(
        0.05, finite_or(declare_parameter<double>("stall_trigger_sec", cfg.stall_trigger_sec),
                        cfg.stall_trigger_sec));
    cfg.post_turn_grace_sec = std::max(
        0.0, finite_or(declare_parameter<double>("post_turn_grace_sec", cfg.post_turn_grace_sec),
                       cfg.post_turn_grace_sec));
    cfg.min_forward_cmd_mps = std::max(
        0.0, finite_or(declare_parameter<double>("min_forward_cmd_mps", cfg.min_forward_cmd_mps),
                       cfg.min_forward_cmd_mps));
    cfg.stall_speed_ratio = std::clamp(
        finite_or(declare_parameter<double>("stall_speed_ratio", cfg.stall_speed_ratio),
                  cfg.stall_speed_ratio),
        0.0, 1.0);
    cfg.front_lift_rocker_rad = finite_or(
        declare_parameter<double>("front_lift_rocker_rad", cfg.front_lift_rocker_rad),
        cfg.front_lift_rocker_rad);
    cfg.front_lift_bogie_rad = finite_or(
        declare_parameter<double>("front_lift_bogie_rad", cfg.front_lift_bogie_rad),
        cfg.front_lift_bogie_rad);
    gated_off_ = !cfg.enabled || !cfg.geometry_verified;
    core_ = umeonigiri_autonomy::ActiveSuspensionCore(cfg);

    // Preallocate JointState message to avoid per-tick heap allocations at 25 Hz.
    susp_msg_.header.frame_id = kAutoFrameId;
    susp_msg_.name.assign(kJointNames.begin(), kJointNames.end());
    susp_msg_.position.assign(kJointNames.size(), 0.0);

    susp_pub_ = create_publisher<sensor_msgs::msg::JointState>("/chassis/suspension_cmd", 10);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
            return;
          }
          cmd_vx_ = msg->linear.x;
          cmd_wz_ = msg->angular.z;
          last_cmd_time_ = now();
          has_cmd_ = true;
        });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          OnOdom(*msg);
        });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          OnImu(*msg);
        });

    // Listen for external (Web UI manual) suspension commands so auto-climb never fights teleop.
    susp_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/chassis/suspension_cmd", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          if (msg->header.frame_id == kAutoFrameId || msg->position.empty()) return;
          // Ignore messages that do not reference any suspension joint when names are provided.
          if (!msg->name.empty()) {
            bool matches_susp = false;
            for (const auto& name : msg->name) {
              for (const char* jn : kJointNames) {
                if (name == jn) {
                  matches_susp = true;
                  break;
                }
              }
              if (matches_susp) break;
            }
            if (!matches_susp) return;
          }
          bool all_zero = true;
          for (double p : msg->position) {
            if (!std::isfinite(p) || std::abs(p) > 1e-3) {
              all_zero = false;
              break;
            }
          }
          core_.NotifyManualOverride(all_zero);
        });

    last_step_time_ = now();
    timer_ = rclcpp::create_timer(
        this, get_clock(),
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(kControlPeriodSec)),
        [this] { Step(); });

    if (!cfg.enabled || !cfg.geometry_verified) {
      RCLCPP_WARN(get_logger(),
                  "active_suspension_controller gated off (enabled=%s geometry_verified=%s); "
                  "no suspension commands will be published",
                  cfg.enabled ? "true" : "false",
                  cfg.geometry_verified ? "true" : "false");
    } else {
      RCLCPP_INFO(get_logger(), "active_suspension_controller ready (position-servo stair gait)");
    }
  }

 private:
  void OnOdom(const nav_msgs::msg::Odometry& msg) {
    const rclcpp::Time t_now = now();
    // Derive forward speed in body X from pose delta so both Gazebo and real odom work identically.
    const auto& q = msg.pose.pose.orientation;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w)) {
      return;
    }
    const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (norm_sq < 1e-12) {
      return;
    }
    const double inv_norm = 1.0 / std::sqrt(norm_sq);
    const double qx = q.x * inv_norm;
    const double qy = q.y * inv_norm;
    const double qz = q.z * inv_norm;
    const double qw = q.w * inv_norm;
    const double siny = 2.0 * (qw * qz + qx * qy);
    const double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double yaw = std::atan2(siny, cosy);
    const double x = msg.pose.pose.position.x;
    const double y = msg.pose.pose.position.y;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
      return;
    }
    const rclcpp::Time msg_stamp =
        (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0)
            ? rclcpp::Time(msg.header.stamp, t_now.get_clock_type())
            : t_now;
    const double twist_vx = msg.twist.twist.linear.x;
    if (std::isfinite(twist_vx)) {
      meas_vx_ = twist_vx;
      last_odom_vel_time_ = t_now;
      has_odom_vel_ = true;
    } else if (has_odom_pose_) {
      const double dt = (msg_stamp - last_odom_time_).seconds();
      if (dt > 5e-3 && dt < kOdomTimeoutSec) {
        const double dx = x - last_odom_x_;
        const double dy = y - last_odom_y_;
        meas_vx_ = (dx * std::cos(yaw) + dy * std::sin(yaw)) / dt;
        last_odom_vel_time_ = t_now;
        has_odom_vel_ = true;
      } else if (dt < 0.0 || dt >= kOdomTimeoutSec) {
        // Invalidate stale velocity across clock resets or long odom gaps.
        has_odom_vel_ = false;
      }
    }
    last_odom_x_ = x;
    last_odom_y_ = y;
    last_odom_time_ = msg_stamp;
    has_odom_pose_ = true;
  }

  void OnImu(const sensor_msgs::msg::Imu& msg) {
    const auto& q = msg.orientation;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w)) {
      return;
    }
    const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (norm_sq < 1e-12) {
      return;
    }
    const double inv_norm = 1.0 / std::sqrt(norm_sq);
    const double qx = q.x * inv_norm;
    const double qy = q.y * inv_norm;
    const double qz = q.z * inv_norm;
    const double qw = q.w * inv_norm;
    const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
    meas_pitch_rad_ = std::asin(sinp);
    const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
    const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
    meas_roll_rad_ = std::atan2(sinr_cosp, cosr_cosp);
    last_imu_time_ = now();
    has_imu_ = true;
  }

  void Step() {
    const rclcpp::Time t_now = now();
    const double dt = (t_now - last_step_time_).seconds();
    last_step_time_ = t_now;
    if (dt <= 0.0) {
      if (dt < 0.0) {
        // Simulation clock jumped backwards (world reset): reset gait state and return to neutral.
        core_.Reset();
        has_cmd_ = false;
        has_odom_pose_ = false;
        has_odom_vel_ = false;
        has_imu_ = false;
        if (!gated_off_) {
          susp_msg_.header.stamp = t_now;
          std::fill(susp_msg_.position.begin(), susp_msg_.position.end(), 0.0);
          susp_pub_->publish(susp_msg_);
        }
      }
      return;
    }

    umeonigiri_autonomy::ActiveSuspensionInput in;
    in.dt_sec = std::clamp(dt, 0.001, 0.1);
    if (has_cmd_) {
      const double cmd_age = (t_now - last_cmd_time_).seconds();
      if (cmd_age >= 0.0 && cmd_age <= kCmdTimeoutSec) {
        in.cmd_vx_mps = cmd_vx_;
        in.cmd_wz_rads = cmd_wz_;
      }
    }
    if (has_odom_vel_) {
      const double odom_age = (t_now - last_odom_vel_time_).seconds();
      if (odom_age >= 0.0 && odom_age <= kOdomTimeoutSec) {
        in.has_odom = true;
        in.meas_vx_mps = meas_vx_;
      }
    }
    if (has_imu_) {
      const double imu_age = (t_now - last_imu_time_).seconds();
      if (imu_age >= 0.0 && imu_age <= kImuTimeoutSec) {
        in.has_imu = true;
        in.pitch_rad = meas_pitch_rad_;
        in.roll_rad = meas_roll_rad_;
      }
    }

    const auto out = core_.Step(in);
    if (out.should_publish) {
      susp_msg_.header.stamp = t_now;
      std::copy(out.target_rad.begin(), out.target_rad.end(), susp_msg_.position.begin());
      susp_pub_->publish(susp_msg_);
    }
  }

  umeonigiri_autonomy::ActiveSuspensionCore core_;
  bool gated_off_{true};
  sensor_msgs::msg::JointState susp_msg_;
  bool has_cmd_{false};
  double cmd_vx_{0.0};
  double cmd_wz_{0.0};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

  bool has_odom_pose_{false};
  bool has_odom_vel_{false};
  double last_odom_x_{0.0};
  double last_odom_y_{0.0};
  double meas_vx_{0.0};
  bool has_imu_{false};
  double meas_pitch_rad_{0.0};
  double meas_roll_rad_{0.0};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_vel_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_imu_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_step_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr susp_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr susp_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

 public:
  void PublishNeutral() {
    if (!susp_pub_ || gated_off_) {
      return;
    }
    susp_msg_.header.stamp = now();
    std::fill(susp_msg_.position.begin(), susp_msg_.position.end(), 0.0);
    susp_pub_->publish(susp_msg_);
  }

  ~ActiveSuspensionControllerNode() override {
    PublishNeutral();
  }
};

}  // namespace umeonigiri_autonomy

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_autonomy::ActiveSuspensionControllerNode)
#else
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<umeonigiri_autonomy::ActiveSuspensionControllerNode>();
  rclcpp::on_shutdown([node]() { node->PublishNeutral(); });
  rclcpp::spin(node);
  node->PublishNeutral();
  rclcpp::shutdown();
  return 0;
}
#endif
