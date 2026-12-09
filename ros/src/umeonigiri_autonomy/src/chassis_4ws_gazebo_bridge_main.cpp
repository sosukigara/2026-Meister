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
#include <unordered_map>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

namespace {

struct WheelSpec {
  const char* wheel_name;
  const char* steer_name;       // nullptr for non-steerable middle wheels
  const char* steer_joint_name; // precomputed to avoid per-callback std::string allocations
  double x;
  double y;
};

// CAD-verified 6W 4WS geometry (ros/config/meister_robot.yaml / A0000_2026マイスター_全体.STEP).
constexpr double kWheelRadiusM = 0.090;
constexpr double kMaxSteerRad = M_PI_2;
constexpr std::array<WheelSpec, 6> kWheels = {{
    {"wheel_fl", "steer_fl", "steer_fl_joint",  0.3037,  0.1713},
    {"wheel_fr", "steer_fr", "steer_fr_joint",  0.3037, -0.1713},
    {"wheel_ml", nullptr,    nullptr,          -0.0004,  0.1713},
    {"wheel_mr", nullptr,    nullptr,          -0.0004, -0.1713},
    {"wheel_rl", "steer_rl", "steer_rl_joint", -0.3037,  0.1713},
    {"wheel_rr", "steer_rr", "steer_rr_joint", -0.3037, -0.1713},
}};
constexpr double kJointStateMinPeriodSec = 0.04;  // 25 Hz cap on /joint_states forwarding
constexpr double kJointStateKeepaliveSec = 0.50;  // 2 Hz keepalive when chassis joints are static
constexpr double kCmdKeepaliveSec = 0.50;         // 2 Hz keepalive when commands are unchanged

constexpr double kCmdTimeoutSec = 0.5;
constexpr double kControlPeriodSec = 0.02;  // 50 Hz
// Realistic FOC wheel angular acceleration cap (12 rad/s^2 ~= 1.08 m/s^2 linear).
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
    // 14 motor rps / 20:1 gear * pi * 0.180 m = 0.396 m/s (meister_robot.yaml).
    max_wheel_speed_mps_ = std::max(0.01, declare_parameter<double>("max_wheel_speed_mps", 0.396));
    publish_joint_states_ = declare_parameter<bool>("publish_joint_states", true);

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    for (size_t i = 0; i < kWheels.size(); ++i) {
      wheel_pubs_[i] = create_publisher<std_msgs::msg::Float64>(
          std::string("/gz/chassis/") + kWheels[i].wheel_name + "/cmd_vel", cmd_qos);
      if (kWheels[i].steer_name != nullptr) {
        steer_pubs_[i] = create_publisher<std_msgs::msg::Float64>(
            std::string("/gz/chassis/") + kWheels[i].steer_name + "/cmd_pos", cmd_qos);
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
                kWheelRadiusM, max_wheel_speed_mps_);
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
      for (size_t i = 0; i < kWheels.size(); ++i) {
        if (kWheels[i].steer_joint_name != nullptr &&
            msg.name[k] == kWheels[i].steer_joint_name &&
            std::isfinite(msg.position[k])) {
          actual_steer_[i] = msg.position[k];
          has_steer_fb_ = true;
        }
      }
    }
    if (publish_joint_states_ && js_pub_) {
      const auto wall_now = std::chrono::steady_clock::now();
      const double elapsed =
          has_js_pub_ ? std::chrono::duration<double>(wall_now - last_js_pub_wall_).count() : 1.0;
      if (elapsed >= kJointStateMinPeriodSec) {
        bool changed = !has_js_pub_ || msg.position.size() != last_js_positions_.size();
        if (!changed) {
          for (size_t k = 0; k < msg.position.size(); ++k) {
            if (std::abs(msg.position[k] - last_js_positions_[k]) > 1e-4) {
              changed = true;
              break;
            }
          }
        }
        if (changed || elapsed >= kJointStateKeepaliveSec) {
          auto out = msg;
          out.header.stamp = now();
          js_pub_->publish(out);
          last_js_positions_ = msg.position;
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

    std::array<double, 6> wheel_v{};
    std::array<double, 6> steer_cmd = last_steer_cmd_;

    // Closed-loop IMU yaw-rate PI trim compensates middle-wheel scrub during 4WS turns.
    double wz_eff = wz;
    const double imu_age = has_imu_ ? (t_now - last_imu_time_).seconds() : -1.0;
    if (std::abs(wz) > 0.05 && has_imu_ && imu_age >= 0.0 && imu_age <= 0.25) {
      const double wz_err = wz - imu_wz_;
      wz_int_ = std::clamp(wz_int_ + wz_err * dt, -0.35, 0.35);
      const double max_trim = 0.25 * std::abs(wz);
      const double trim = std::clamp(0.45 * wz_err + 2.20 * wz_int_, -max_trim, max_trim);
      wz_eff = wz + trim;
    } else {
      wz_int_ = 0.0;
    }

    const bool moving = (std::abs(vx) > 1e-4) || (std::abs(wz_eff) > 1e-4);
    if (moving) {
      double max_abs_v = 0.0;
      for (size_t i = 0; i < kWheels.size(); ++i) {
        const double v_xi = vx - wz_eff * kWheels[i].y;
        const double v_yi = wz_eff * kWheels[i].x;
        if (kWheels[i].steer_name != nullptr) {
          double angle = std::atan2(v_yi, v_xi);
          double dir = 1.0;
          // Wrap into [-pi/2, pi/2] by reversing wheel spin so servos never hit +/-90 deg stops.
          if (angle > M_PI_2) {
            angle -= M_PI;
            dir = -1.0;
          } else if (angle < -M_PI_2) {
            angle += M_PI;
            dir = -1.0;
          }
          // Hysteresis near +/-pi/2 boundary to prevent 180-deg servo chattering when vx ~= 0.
          if (std::abs(std::abs(angle) - M_PI_2) < 0.08) {
            const double flipped = (angle >= 0.0) ? (angle - M_PI) : (angle + M_PI);
            if (std::abs(flipped) <= kMaxSteerRad + 0.08 &&
                std::abs(flipped - last_steer_cmd_[i]) < std::abs(angle - last_steer_cmd_[i])) {
              angle = flipped;
              dir = -dir;
            }
          }
          steer_cmd[i] = std::clamp(angle, -kMaxSteerRad, kMaxSteerRad);
          wheel_v[i] = dir * std::hypot(v_xi, v_yi);
        } else {
          wheel_v[i] = v_xi;
        }
        max_abs_v = std::max(max_abs_v, std::abs(wheel_v[i]));
      }
      if (max_abs_v > max_wheel_speed_mps_ && max_abs_v > 1e-6) {
        const double scale = max_wheel_speed_mps_ / max_abs_v;
        for (double& v : wheel_v) {
          v *= scale;
        }
      }
      // Cosine-attenuate wheel speed while 4WS forks slew across large angle changes to avoid tire scrub.
      if (has_steer_fb_) {
        double max_err = 0.0;
        for (size_t i = 0; i < kWheels.size(); ++i) {
          if (kWheels[i].steer_name != nullptr) {
            max_err = std::max(max_err, std::abs(steer_cmd[i] - actual_steer_[i]));
          }
        }
        if (max_err > 0.25) {
          const double align_scale = std::max(0.35, std::cos(std::min(max_err, M_PI_2)));
          for (double& v : wheel_v) {
            v *= align_scale;
          }
        }
      }
      last_steer_cmd_ = steer_cmd;
    }

    const auto wall_now = std::chrono::steady_clock::now();
    const bool keepalive =
        !has_cmd_pub_ ||
        std::chrono::duration<double>(wall_now - last_cmd_pub_wall_).count() >= kCmdKeepaliveSec;

    const double max_dw = kMaxWheelAccelRadS2 * dt;
    for (size_t i = 0; i < kWheels.size(); ++i) {
      const double target_w = wheel_v[i] / kWheelRadiusM;
      const double dw = std::clamp(target_w - last_wheel_w_[i], -max_dw, max_dw);
      last_wheel_w_[i] += dw;
      if (keepalive || std::abs(last_wheel_w_[i] - pub_wheel_w_[i]) > 1e-4) {
        std_msgs::msg::Float64 w_msg;
        w_msg.data = last_wheel_w_[i];
        wheel_pubs_[i]->publish(w_msg);
        pub_wheel_w_[i] = last_wheel_w_[i];
      }
      if (steer_pubs_[i] &&
          (keepalive || std::abs(steer_cmd[i] - pub_steer_cmd_[i]) > 1e-4)) {
        std_msgs::msg::Float64 s_msg;
        s_msg.data = steer_cmd[i];
        steer_pubs_[i]->publish(s_msg);
        pub_steer_cmd_[i] = steer_cmd[i];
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

  double max_wheel_speed_mps_{0.396};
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
  bool has_imu_{false};
  double imu_wz_{0.0};
  double wz_int_{0.0};
  rclcpp::Time last_imu_time_{0, 0, RCL_ROS_TIME};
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
  rclcpp::spin(std::make_shared<Chassis4wsGazeboBridge>());
  rclcpp::shutdown();
  return 0;
}
