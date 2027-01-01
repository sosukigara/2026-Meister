// SPDX-License-Identifier: MIT
// Executes parsed REP-103 voice/text commands via /odom closed-loop /cmd_vel, NavSink, and ArmSink.
#ifndef UMEONIGIRI_WEBNAV_COMMAND_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_COMMAND_WORKER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "umeonigiri_webnav/map_listener.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

struct MotionStep {
  enum class Kind { kLinear, kTurn, kGrasp, kUnsupportedWork, kWait, kNavigate };
  Kind kind = Kind::kLinear;
  double value = 0.0;            // signed meters (kLinear), signed radians (kTurn), or seconds (kWait)
  std::string speed = "normal";  // "slow", "normal", "fast"
  std::string label;
  double x = 0.0;                // map-frame target pose for kNavigate
  double y = 0.0;
  double yaw = 0.0;
};

// Pure helpers exposed for unit testing without ROS.
double NormalizeAngleRad(double rad);
std::string ParseCommandPayload(const nlohmann::json& payload, std::vector<MotionStep>* steps,
                                bool* is_stop);
double ComputeLinearSpeed(double remaining_m, const std::string& speed, bool backward,
                          double max_linear_mps = 0.17);
double ComputeAngularSpeed(double remaining_rad, const std::string& speed,
                           double max_angular_rad_s = 0.45);

class CommandWorker : public CommandSink {
 public:
  CommandWorker(
      NavSink* nav_sink = nullptr, ArmSink* arm_sink = nullptr,
      rclcpp::Node::SharedPtr shared_node = nullptr,
      const MapListener* map_listener = nullptr,
      rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr shared_cmd_vel_pub = nullptr);
  ~CommandWorker() override;

  CommandWorker(const CommandWorker&) = delete;
  CommandWorker& operator=(const CommandWorker&) = delete;

  void Start();
  void Stop();
  void SetEstopSink(EstopSink* estop_sink) {
    estop_sink_.store(estop_sink, std::memory_order_release);
  }

  nlohmann::json Status() const override;
  std::string Execute(const nlohmann::json& payload) override;
  void Cancel() override;

 private:
  struct Job {
    std::uint64_t id = 0;
    std::string raw_text;
    std::string intent;
    std::string nlu_tier;
    double confidence = 0.0;
    std::vector<MotionStep> steps;
  };

  bool IsCanceled(std::uint64_t job_id) const;
  void RunMotionLoop();
  void ExecuteJob(const Job& job);
  std::string ExecuteLinearStep(const MotionStep& step, std::uint64_t job_id,
                                std::size_t step_idx, std::size_t total_steps);
  std::string ExecuteTurnStep(const MotionStep& step, std::uint64_t job_id,
                              std::size_t step_idx, std::size_t total_steps);
  std::string ExecuteWaitStep(const MotionStep& step, std::uint64_t job_id,
                              std::size_t step_idx, std::size_t total_steps);
  std::string ExecuteNavigateStep(const MotionStep& step, std::uint64_t job_id,
                                  std::size_t step_idx, std::size_t total_steps);
  std::string ExecuteGraspStep();
  std::string CheckScanGate(bool backward, bool turning) const;
  void OnScan(const sensor_msgs::msg::LaserScan::SharedPtr& msg);
  void PublishTwist(double vx, double wz);
  void PublishZeroBurst();
  std::optional<OdomPose> LatestOdom(std::chrono::milliseconds max_age) const;
  void SetStatus(const nlohmann::json& patch);
  void SetJobStatus(std::uint64_t job_id, const nlohmann::json& patch);

  NavSink* nav_sink_ = nullptr;
  ArmSink* arm_sink_ = nullptr;
  const MapListener* map_listener_ = nullptr;
  std::atomic<EstopSink*> estop_sink_{nullptr};

  std::shared_ptr<rclcpp::Node> node_;
  bool owns_executor_ = true;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr fallback_odom_sub_;
  mutable std::mutex fallback_odom_lock_;
  std::optional<OdomPose> fallback_odom_pose_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  mutable std::mutex scan_lock_;
  std::vector<float> scan_ranges_;
  float scan_angle_min_{0.0f};
  float scan_angle_increment_{0.0f};
  std::chrono::steady_clock::time_point scan_stamp_{};
  bool has_scan_{false};
  double max_linear_vel_{0.17};
  double max_angular_vel_{0.45};

  mutable std::mutex lock_;
  std::condition_variable wakeup_;
  std::deque<Job> queue_;
  bool running_ = false;
  std::atomic<bool> started_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<std::uint64_t> job_seq_{0};
  std::atomic<std::uint64_t> canceled_up_to_{0};

  nlohmann::json status_ = nlohmann::json{
      {"state", "idle"},
      {"message", "待機中"},
      {"raw_text", ""},
      {"intent", ""},
      {"nlu_tier", ""},
      {"step_index", 0},
      {"step_count", 0},
      {"current_action", ""},
      {"progress", 0.0},
  };

  std::thread ros_thread_;
  std::thread worker_thread_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_COMMAND_WORKER_HPP_
