// SPDX-License-Identifier: MIT
/// 6-wheel 4WS rocker-bogie kinematics bridge for Gazebo Harmonic.
/// Converts /cmd_vel into exact ICR steering angles (4WS) and wheel angular velocities (6WD)
/// matching ros/config/meister_robot.yaml & firmware/main_board/src/kinematics.cpp.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

#include "umeonigiri_autonomy/chassis_4ws_kinematics.hpp"

namespace {

using umeonigiri_autonomy::kChassisWheelRadiusM;
using umeonigiri_autonomy::kChassisWheels;

constexpr double kJointStateMinPeriodSec = 0.04;  // 25 Hz cap on /joint_states forwarding
constexpr double kJointStateKeepaliveSec = 0.50;  // 2 Hz keepalive when chassis joints are static
constexpr double kCmdKeepaliveSec = 0.50;         // 2 Hz keepalive when commands are unchanged

constexpr double kCmdTimeoutSec = 0.5;
constexpr double kControlPeriodSec = 0.02;  // 50 Hz
// Realistic FOC wheel angular acceleration cap (28 rad/s^2 ~= 2.52 m/s^2 linear at R = 0.090 m).
constexpr double kMaxWheelAccelRadS2 = 28.0;

struct SuspensionSpec {
  const char* topic_stem;
  const char* joint_name;
  double limit_rad;
};

// Matches chassis.xacro rocker (+/-30 deg) and bogie (+/-35 deg) joint limits.
constexpr std::array<SuspensionSpec, 4> kSuspensionJoints = {{
    {"rocker_left",  "rocker_left_joint",  0.5236},
    {"rocker_right", "rocker_right_joint", 0.5236},
    {"bogie_left",   "bogie_left_joint",   0.6109},
    {"bogie_right",  "bogie_right_joint",  0.6109},
}};
// Slew-rate limit avoids impulsive ground-reaction spikes during stair articulation.
constexpr double kMaxSuspSpeedRadS = 1.5;

}  // namespace

class Chassis4wsGazeboBridge : public rclcpp::Node {
 public:
  Chassis4wsGazeboBridge() : rclcpp::Node("chassis_4ws_gazebo_bridge") {
    // 12 motor rps / 20:1 gear * pi * 0.180 m = 0.339 m/s (meister_robot.yaml FOC rated).
    const double raw_vmax = declare_parameter<double>("max_wheel_speed_mps", 0.339);
    max_wheel_speed_mps_ = std::isfinite(raw_vmax) ? std::clamp(raw_vmax, 0.01, 5.0) : 0.339;
    publish_joint_states_ = declare_parameter<bool>("publish_joint_states", true);

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    for (size_t i = 0; i < kChassisWheels.size(); ++i) {
      wheel_pubs_[i] = create_publisher<std_msgs::msg::Float64>(
          std::string("/gz/chassis/") + kChassisWheels[i].wheel_name + "/cmd_vel", cmd_qos);
      if (kChassisWheels[i].steer_name != nullptr) {
        steer_pubs_[i] = create_publisher<std_msgs::msg::Float64>(
            std::string("/gz/chassis/") + kChassisWheels[i].steer_name + "/cmd_pos", cmd_qos);
      }
      last_steer_cmd_[i] = 0.0;
      actual_steer_[i] = 0.0;
    }
    for (size_t i = 0; i < kSuspensionJoints.size(); ++i) {
      susp_pubs_[i] = create_publisher<std_msgs::msg::Float64>(
          std::string("/gz/chassis/") + kSuspensionJoints[i].topic_stem + "/cmd_pos", cmd_qos);
    }

    if (publish_joint_states_) {
      js_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    }

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Ignoring non-finite /cmd_vel");
            return;
          }
          target_vx_ = msg->linear.x;
          target_wz_ = msg->angular.z;
          last_cmd_time_ = now();
          has_cmd_ = true;
        });

    gz_js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/model/umeonigiri_bot/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          OnGzJointStates(*msg);
        });

    susp_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/chassis/suspension_cmd", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          OnSuspensionCmd(*msg);
        });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          if (std::isfinite(msg->angular_velocity.z)) {
            imu_wz_ = msg->angular_velocity.z;
            last_imu_time_ = now();
            has_imu_ = true;
          }
        });

    last_step_time_ = now();
    timer_ = rclcpp::create_timer(
        this, get_clock(),
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(kControlPeriodSec)),
        [this] { Step(); });

    RCLCPP_INFO(get_logger(),
                "C++ chassis_4ws_gazebo_bridge ready (6WD+4WS ICR, R=%.3fm, vmax=%.3fm/s)",
                kChassisWheelRadiusM, max_wheel_speed_mps_);
  }

  void PublishZeroVelocity() {
    std_msgs::msg::Float64 zero_msg;
    zero_msg.data = 0.0;
    for (size_t i = 0; i < kChassisWheels.size(); ++i) {
      if (wheel_pubs_[i]) {
        wheel_pubs_[i]->publish(zero_msg);
        last_wheel_w_[i] = 0.0;
        pub_wheel_w_[i] = 0.0;
      }
    }
  }

  ~Chassis4wsGazeboBridge() override {
    PublishZeroVelocity();
  }

 private:
  void OnSuspensionCmd(const sensor_msgs::msg::JointState& msg) {
    const size_t n = std::min(msg.name.size(), msg.position.size());
    for (size_t k = 0; k < n; ++k) {
      const double pos = msg.position[k];
      if (!std::isfinite(pos)) continue;
      for (size_t i = 0; i < kSuspensionJoints.size(); ++i) {
        if (msg.name[k] == kSuspensionJoints[i].joint_name ||
            msg.name[k] == kSuspensionJoints[i].topic_stem) {
          target_susp_[i] = std::clamp(pos, -kSuspensionJoints[i].limit_rad,
                                       kSuspensionJoints[i].limit_rad);
        }
      }
    }
  }

  void OnGzJointStates(const sensor_msgs::msg::JointState& msg) {
    const size_t n = std::min(msg.name.size(), msg.position.size());
    for (size_t k = 0; k < n; ++k) {
      if (!std::isfinite(msg.position[k])) continue;
      for (size_t i = 0; i < kChassisWheels.size(); ++i) {
        if (kChassisWheels[i].steer_joint_name != nullptr &&
            msg.name[k] == kChassisWheels[i].steer_joint_name) {
          actual_steer_[i] = msg.position[k];
          has_steer_fb_ = true;
          last_steer_fb_time_ = now();
        }
      }
    }
    if (publish_joint_states_ && js_pub_) {
      const auto wall_now = std::chrono::steady_clock::now();
      const double elapsed =
          has_js_pub_ ? std::chrono::duration<double>(wall_now - last_js_pub_wall_).count() : 1.0;
      if (elapsed >= kJointStateMinPeriodSec) {
        const bool changed = !has_js_pub_ ||
            umeonigiri_autonomy::HasJointPositionChange(msg.position, last_js_positions_, 1e-4);
        if (changed || elapsed >= kJointStateKeepaliveSec) {
          js_out_ = msg;
          js_out_.header.stamp = now();
          js_pub_->publish(js_out_);
          if (last_js_positions_.size() != msg.position.size()) {
            last_js_positions_.assign(msg.position.size(), 0.0);
          }
          for (size_t k = 0; k < msg.position.size(); ++k) {
            if (std::isfinite(msg.position[k])) {
              last_js_positions_[k] = msg.position[k];
            }
          }
          last_js_pub_wall_ = wall_now;
          has_js_pub_ = true;
        }
      }
    }
  }

  void Step() {
    const rclcpp::Time t_now = now();
    const double raw_dt = (t_now - last_step_time_).seconds();
    last_step_time_ = t_now;
    if (raw_dt <= 0.0) {
      if (raw_dt < 0.0) {
        // Sim clock jumped backwards (world reset); clear integrator, commands, and cached states.
        wz_int_ = 0.0;
        has_cmd_ = false;
        has_imu_ = false;
        has_steer_fb_ = false;
        actual_steer_.fill(0.0);
        last_steer_cmd_.fill(0.0);
        last_wheel_w_.fill(0.0);
        last_susp_cmd_.fill(0.0);
        target_susp_.fill(0.0);
        pub_wheel_w_.fill(0.0);
        pub_steer_cmd_.fill(0.0);
        pub_susp_cmd_.fill(0.0);
        has_cmd_pub_ = false;
        has_js_pub_ = false;
        last_js_positions_.clear();
      }
      return;
    }
    const double dt = std::clamp(raw_dt, 0.001, 0.1);

    double vx = 0.0;
    double wz = 0.0;
    if (has_cmd_) {
      const double cmd_age = (t_now - last_cmd_time_).seconds();
      if (cmd_age >= 0.0 && cmd_age <= kCmdTimeoutSec) {
        vx = target_vx_;
        wz = target_wz_;
      }
    }

    // Expire stale steer feedback if joint_states drops out so cosine scaling doesn't lock on old angles.
    const double steer_fb_age = has_steer_fb_ ? (t_now - last_steer_fb_time_).seconds() : -1.0;
    const bool steer_fb_fresh = has_steer_fb_ && steer_fb_age >= 0.0 && steer_fb_age <= 0.25;
    double max_steer_err = 0.0;
    if (steer_fb_fresh) {
      for (size_t i = 0; i < kChassisWheels.size(); ++i) {
        if (kChassisWheels[i].steer_name != nullptr && std::isfinite(actual_steer_[i])) {
          max_steer_err = std::max(max_steer_err, std::abs(last_steer_cmd_[i] - actual_steer_[i]));
        }
      }
    }

    // Closed-loop IMU yaw-rate PI trim compensates middle-wheel scrub during 4WS turns
    // with smooth authority ramp, anti-windup, and slew freeze while forks are turning.
    double wz_eff = wz;
    const double imu_age = has_imu_ ? (t_now - last_imu_time_).seconds() : -1.0;
    const double abs_wz = std::abs(wz);
    const double blend = std::clamp((abs_wz - 0.02) / 0.06, 0.0, 1.0);
    if (blend > 0.0 && has_imu_ && imu_age >= 0.0 && imu_age <= 0.25) {
      const double wz_err = wz - imu_wz_;
      const double max_trim = 0.25 * abs_wz * blend;
      const double raw_trim = 0.45 * wz_err + 2.20 * wz_int_;
      const bool saturated =
          (raw_trim >= max_trim && wz_err > 0.0) ||
          (raw_trim <= -max_trim && wz_err < 0.0);
      if (!saturated && max_steer_err <= 0.25) {
        wz_int_ = std::clamp(wz_int_ + wz_err * dt * blend, -0.35, 0.35);
      }
      const double trim = std::clamp(0.45 * wz_err + 2.20 * wz_int_, -max_trim, max_trim);
      wz_eff = wz + trim;
    } else {
      wz_int_ *= std::exp(-5.0 * dt);
    }

    const auto kin = umeonigiri_autonomy::ComputeChassis4wsKinematics(
        vx, wz_eff, max_wheel_speed_mps_, last_steer_cmd_, steer_fb_fresh, actual_steer_);
    if (kin.moving) {
      last_steer_cmd_ = kin.steer_rad;
    }

    const auto wall_now = std::chrono::steady_clock::now();
    const bool keepalive =
        !has_cmd_pub_ ||
        std::chrono::duration<double>(wall_now - last_cmd_pub_wall_).count() >= kCmdKeepaliveSec;

    const double max_dw = kMaxWheelAccelRadS2 * dt;
    for (size_t i = 0; i < kChassisWheels.size(); ++i) {
      const double target_w = kin.wheel_omega_rads[i];
      const double dw = std::clamp(target_w - last_wheel_w_[i], -max_dw, max_dw);
      last_wheel_w_[i] += dw;
      if (keepalive || std::abs(last_wheel_w_[i] - pub_wheel_w_[i]) > 1e-4) {
        std_msgs::msg::Float64 w_msg;
        w_msg.data = last_wheel_w_[i];
        wheel_pubs_[i]->publish(w_msg);
        pub_wheel_w_[i] = last_wheel_w_[i];
      }
      if (steer_pubs_[i] &&
          (keepalive || std::abs(kin.steer_rad[i] - pub_steer_cmd_[i]) > 1e-4)) {
        std_msgs::msg::Float64 s_msg;
        s_msg.data = kin.steer_rad[i];
        steer_pubs_[i]->publish(s_msg);
        pub_steer_cmd_[i] = kin.steer_rad[i];
      }
    }

    const double max_ds = kMaxSuspSpeedRadS * dt;
    for (size_t i = 0; i < kSuspensionJoints.size(); ++i) {
      const double ds = std::clamp(target_susp_[i] - last_susp_cmd_[i], -max_ds, max_ds);
      last_susp_cmd_[i] += ds;
      if (keepalive || std::abs(last_susp_cmd_[i] - pub_susp_cmd_[i]) > 1e-4) {
        std_msgs::msg::Float64 susp_msg;
        susp_msg.data = last_susp_cmd_[i];
        susp_pubs_[i]->publish(susp_msg);
        pub_susp_cmd_[i] = last_susp_cmd_[i];
      }
    }
    if (keepalive) {
      last_cmd_pub_wall_ = wall_now;
      has_cmd_pub_ = true;
    }
  }

  double max_wheel_speed_mps_{0.339};
  bool publish_joint_states_{true};
  bool has_cmd_{false};
  bool has_steer_fb_{false};
  double target_vx_{0.0};
  double target_wz_{0.0};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  std::array<double, 6> last_steer_cmd_{};
  std::array<double, 6> last_wheel_w_{};
  std::array<double, 6> actual_steer_{};
  std::array<double, 4> target_susp_{};
  std::array<double, 4> last_susp_cmd_{};
  std::array<double, 6> pub_wheel_w_{};
  std::array<double, 6> pub_steer_cmd_{};
  std::array<double, 4> pub_susp_cmd_{};
  bool has_cmd_pub_{false};
  std::chrono::steady_clock::time_point last_cmd_pub_wall_{};
  bool has_js_pub_{false};
  std::chrono::steady_clock::time_point last_js_pub_wall_{};
  std::vector<double> last_js_positions_;
  sensor_msgs::msg::JointState js_out_;
  bool has_imu_{false};
  double imu_wz_{0.0};
  double wz_int_{0.0};
  rclcpp::Time last_imu_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_steer_fb_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_step_time_{0, 0, RCL_ROS_TIME};

  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 6> wheel_pubs_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 6> steer_pubs_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 4> susp_pubs_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gz_js_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr susp_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Chassis4wsGazeboBridge>();
  rclcpp::on_shutdown([node]() { node->PublishZeroVelocity(); });
  rclcpp::spin(node);
  node->PublishZeroVelocity();
  rclcpp::shutdown();
  return 0;
}
