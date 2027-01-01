// SPDX-License-Identifier: MIT
// Manual /cmd_vel teleoperation with dead-man watchdog and rocker-bogie joint angle control.
#ifndef UMEONIGIRI_WEBNAV_TELEOP_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_TELEOP_WORKER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

// Matches ros/config/meister_robot.yaml (339 mm/s, 12 rps FOC rated) and chassis.xacro joint limits.
inline constexpr double kTeleopMaxLinearMps = 0.339;
inline constexpr double kTeleopMaxAngularRadS = 1.5;
inline constexpr double kRockerLimitRad = 0.5236;  // +/- 30 deg
inline constexpr double kBogieLimitRad = 0.6109;   // +/- 35 deg

class TeleopWorker : public TeleopSink {
 public:
  TeleopWorker(
      NavSink* nav_sink = nullptr, CommandSink* command_sink = nullptr,
      rclcpp::Node::SharedPtr shared_node = nullptr,
      rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr shared_cmd_vel_pub = nullptr);
  ~TeleopWorker() override;

  TeleopWorker(const TeleopWorker&) = delete;
  TeleopWorker& operator=(const TeleopWorker&) = delete;

  void Start();
  void Stop();

  nlohmann::json Status() const override;
  std::string SetVelocity(double vx, double wz) override;
  void StopDrive() override;
  std::string SetSuspension(double rocker_left, double rocker_right,
                            double bogie_left, double bogie_right,
                            const std::string& mode) override;
  void ResetSuspension() override;

 private:
  void OnTimer();
  void OnJointStates(const sensor_msgs::msg::JointState& msg);
  void PublishTwistLocked(double vx, double wz);
  void PublishSuspensionLocked(const std::array<double, 4>& angles);

  NavSink* nav_sink_ = nullptr;
  CommandSink* command_sink_ = nullptr;

  std::shared_ptr<rclcpp::Node> node_;
  bool owns_executor_ = true;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  std::atomic<bool> started_{false};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr suspension_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  mutable std::mutex mutex_;
  bool drive_active_ = false;
  bool canceling_autonomy_ = false;
  std::uint64_t cancel_epoch_ = 0;
  double cmd_vx_ = 0.0;
  double cmd_wz_ = 0.0;
  std::chrono::steady_clock::time_point last_drive_cmd_{};
  int watchdog_zero_ticks_ = 0;

  bool suspension_commanded_ = false;
  std::string suspension_mode_ = "sync";
  std::array<double, 4> target_susp_{0.0, 0.0, 0.0, 0.0};
  std::array<double, 4> actual_susp_{0.0, 0.0, 0.0, 0.0};
  bool has_susp_feedback_ = false;
  std::uint32_t tick_count_ = 0;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_TELEOP_WORKER_HPP_
