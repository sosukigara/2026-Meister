// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/estop_worker.hpp"

#include <chrono>
#include <future>

namespace umeonigiri_webnav {
namespace {

constexpr auto kServiceWait = std::chrono::milliseconds(300);
constexpr auto kServiceCallTimeout = std::chrono::seconds(2);

}  // namespace

EstopWorker::EstopWorker(rclcpp::Node::SharedPtr shared_node, NavSink* nav_sink,
                         CommandSink* command_sink, TeleopSink* teleop_sink,
                         GamepadSink* gamepad_sink)
    : nav_sink_(nav_sink),
      command_sink_(command_sink),
      teleop_sink_(teleop_sink),
      gamepad_sink_(gamepad_sink),
      node_(shared_node ? shared_node
                        : std::make_shared<rclcpp::Node>("umeonigiri_webnav_estop")) {
  estop_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/estop", 10);
  foc_arm_client_ = node_->create_client<std_srvs::srv::Trigger>("/foc/arm");
  foc_stop_client_ = node_->create_client<std_srvs::srv::Trigger>("/foc/stop");
  // Remote E-STOP (FOC fault, main_board link loss) must also halt WebUI-originated motion.
  estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/estop", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
          if (!engaged_.exchange(true, std::memory_order_acq_rel)) {
            HaltMotionSinks();
          }
        } else {
          engaged_.store(false, std::memory_order_release);
        }
      });
}

void EstopWorker::HaltMotionSinks() {
  if (nav_sink_ != nullptr) nav_sink_->Cancel();
  if (command_sink_ != nullptr) command_sink_->Cancel();
  if (gamepad_sink_ != nullptr) gamepad_sink_->SetEnabled(false);
  if (teleop_sink_ != nullptr) teleop_sink_->StopDrive();
}

void EstopWorker::Start() { started_.store(true); }

void EstopWorker::Stop() {
  started_.store(false);
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr arm_client;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sub = std::move(estop_sub_);
    pub = std::move(estop_pub_);
    arm_client = std::move(foc_arm_client_);
    stop_client = std::move(foc_stop_client_);
  }
}

void EstopWorker::PublishEstop(bool engaged) {
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pub = estop_pub_;
  }
  if (!pub || !rclcpp::ok()) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = engaged;
  pub->publish(msg);
}

nlohmann::json EstopWorker::Status() const {
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr arm_client;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client;
  std::string last_action;
  std::string last_error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    arm_client = foc_arm_client_;
    stop_client = foc_stop_client_;
    last_action = last_action_;
    last_error = last_error_;
  }
  return nlohmann::json{
      {"engaged", engaged_.load()},
      {"foc_arm_available", static_cast<bool>(arm_client) && arm_client->service_is_ready()},
      {"foc_stop_available", static_cast<bool>(stop_client) && stop_client->service_is_ready()},
      {"last_action", last_action},
      {"last_error", last_error},
  };
}

std::string EstopWorker::Engage() {
  engaged_.store(true, std::memory_order_release);
  HaltMotionSinks();
  PublishEstop(true);
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_client = foc_stop_client_;
  }
  std::string message;
  const std::string error = CallTrigger(stop_client, "/foc/stop", &message);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_action_ = "engage";
    last_error_ = error;
  }
  // A missing FOC bridge is not fatal: /estop still reaches both bridges when they exist.
  return error;
}

std::string EstopWorker::Release() {
  engaged_.store(false, std::memory_order_release);
  PublishEstop(false);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_action_ = "release";
    last_error_.clear();
  }
  return "";
}

std::string EstopWorker::CallTrigger(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
    const char* name, std::string* message) {
  if (!client) {
    return std::string(name) + " client unavailable";
  }
  if (!client->wait_for_service(kServiceWait)) {
    return std::string("FOC service ") + name + " not available";
  }
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = client->async_send_request(req);
  if (future.wait_for(kServiceCallTimeout) != std::future_status::ready) {
    client->remove_pending_request(future);
    return std::string("FOC service ") + name + " timed out";
  }
  const auto res = future.get();
  if (message != nullptr && res) {
    *message = res->message;
  }
  if (!res || !res->success) {
    return (!res || res->message.empty()) ? std::string(name) + " failed" : res->message;
  }
  return "";
}

std::string EstopWorker::FocArm() {
  if (engaged_.load()) {
    return "E-STOP is active; clear it before arming FOC";
  }
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr arm_client;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    arm_client = foc_arm_client_;
  }
  std::string message;
  const std::string error = CallTrigger(arm_client, "/foc/arm", &message);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_action_ = "foc_arm";
    last_error_ = error;
  }
  if (!error.empty()) {
    return error;
  }
  return "";
}

std::string EstopWorker::FocStop() {
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_client = foc_stop_client_;
  }
  std::string message;
  const std::string error = CallTrigger(stop_client, "/foc/stop", &message);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_action_ = "foc_stop";
    last_error_ = error;
  }
  return error;
}

}  // namespace umeonigiri_webnav
