// SPDX-License-Identifier: MIT
// Web UI software E-STOP: publishes /estop and drives the FOC /foc/arm + /foc/stop services.
#ifndef UMEONIGIRI_WEBNAV_ESTOP_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_ESTOP_WORKER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

class EstopWorker : public EstopSink {
 public:
  explicit EstopWorker(rclcpp::Node::SharedPtr shared_node = nullptr,
                       NavSink* nav_sink = nullptr, CommandSink* command_sink = nullptr,
                       TeleopSink* teleop_sink = nullptr, GamepadSink* gamepad_sink = nullptr);
  ~EstopWorker() override = default;

  EstopWorker(const EstopWorker&) = delete;
  EstopWorker& operator=(const EstopWorker&) = delete;

  void Start();
  void Stop();

  nlohmann::json Status() const override;
  std::string Engage() override;
  std::string Release() override;
  std::string FocArm() override;
  std::string FocStop() override;

 private:
  std::string CallTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
                          const char* name, std::string* message);
  void PublishEstop(bool engaged);
  void HaltMotionSinks();

  NavSink* nav_sink_ = nullptr;
  CommandSink* command_sink_ = nullptr;
  TeleopSink* teleop_sink_ = nullptr;
  GamepadSink* gamepad_sink_ = nullptr;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr foc_arm_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr foc_stop_client_;

  std::atomic<bool> engaged_{false};
  std::atomic<bool> started_{false};
  mutable std::mutex mutex_;
  std::string last_action_;
  std::string last_error_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ESTOP_WORKER_HPP_
