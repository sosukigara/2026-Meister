// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_ARM_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_ARM_WORKER_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "umeonigiri_webnav/manual_arm_controller.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

class ArmWorker : public ArmSink {
 public:
  explicit ArmWorker(NavSink* nav_sink = nullptr,
                     rclcpp::Node::SharedPtr shared_node = nullptr);
  ~ArmWorker() override;

  ArmWorker(const ArmWorker&) = delete;
  ArmWorker& operator=(const ArmWorker&) = delete;

  void Start();
  void Stop();

  nlohmann::json Status() const override;
  std::string Trigger() override;
  std::string ResetSearch() override;
  std::string SetStopOnDetect(bool enabled) override;
  nlohmann::json ManualStatus() const override;
  std::string ManualApply(const nlohmann::json& target) override;
  std::string ManualStop() override;

 private:
  std::string CallTriggerService(
      const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
      const char* name);

  NavSink* nav_sink_ = nullptr;
  std::shared_ptr<rclcpp::Node> node_;
  bool owns_executor_ = true;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  std::atomic<bool> started_{false};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr target_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr telemetry_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr grasp_result_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr trigger_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr stop_on_detect_client_;
  std::unique_ptr<ManualArmController> manual_;

  mutable std::mutex mutex_;
  bool has_state_ = false;
  bool stop_on_detect_ = true;
  std::string state_ = "OFFLINE";
  std::string last_base_state_ = "OFFLINE";
  std::string active_target_;
  nlohmann::json telemetry_ = nlohmann::json::object();
  nlohmann::json last_grasp_result_ = nlohmann::json::object();
  std::chrono::steady_clock::time_point last_update_{};
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ARM_WORKER_HPP_
