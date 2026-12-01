// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/arm_worker.hpp"

#include <chrono>
#include <future>

namespace umeonigiri_webnav {
namespace {

constexpr auto kServiceWait = std::chrono::milliseconds(500);
constexpr auto kServiceCallTimeout = std::chrono::seconds(2);

std::string BaseStateOf(const std::string& raw) {
  const auto colon = raw.find(':');
  return colon == std::string::npos ? raw : raw.substr(0, colon);
}

}  // namespace

ArmWorker::ArmWorker()
    : node_(std::make_shared<rclcpp::Node>("umeonigiri_webnav_arm")) {
  state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/auto_grasp/state", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = msg->data;
        has_state_ = true;
        last_update_ = std::chrono::steady_clock::now();
      });

  target_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/auto_grasp/active_target", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_target_ = msg->data;
        last_update_ = std::chrono::steady_clock::now();
      });

  telemetry_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/auto_grasp/telemetry", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        auto parsed = nlohmann::json::parse(msg->data, nullptr, false);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!parsed.is_discarded() && parsed.is_object()) {
          telemetry_ = std::move(parsed);
          if (telemetry_.contains("state") && telemetry_["state"].is_string()) {
            state_ = telemetry_["state"].get<std::string>();
            has_state_ = true;
          }
        }
        last_update_ = std::chrono::steady_clock::now();
      });

  grasp_result_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/auto_grasp/grasp_result", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        auto parsed = nlohmann::json::parse(msg->data, nullptr, false);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!parsed.is_discarded() && parsed.is_object()) {
          last_grasp_result_ = std::move(parsed);
        }
        last_update_ = std::chrono::steady_clock::now();
      });

  trigger_client_ = node_->create_client<std_srvs::srv::Trigger>("/auto_grasp/trigger");
  reset_client_ = node_->create_client<std_srvs::srv::Trigger>("/auto_grasp/reset_search");
  executor_.add_node(node_);
}

ArmWorker::~ArmWorker() { Stop(); }

void ArmWorker::Start() {
  if (started_) return;
  started_ = true;
  thread_ = std::thread([this] { executor_.spin(); });
}

void ArmWorker::Stop() {
  if (!started_) return;
  executor_.cancel();
  if (thread_.joinable()) {
    thread_.join();
  }
  started_ = false;
}

nlohmann::json ArmWorker::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  double age_s = -1.0;
  if (has_state_) {
    age_s = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - last_update_)
                .count();
  }
  return nlohmann::json{
      {"available", has_state_},
      {"state", state_},
      {"base_state", BaseStateOf(state_)},
      {"active_target", active_target_},
      {"telemetry", telemetry_},
      {"last_grasp_result", last_grasp_result_},
      {"updated_age_s", age_s},
  };
}

std::string ArmWorker::CallTriggerService(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
    const char* name) {
  if (!client->wait_for_service(kServiceWait)) {
    return std::string("アームサービス ") + name + " が起動していません";
  }
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = client->async_send_request(req);
  if (future.wait_for(kServiceCallTimeout) != std::future_status::ready) {
    return std::string("アームサービス ") + name + " がタイムアウトしました";
  }
  const auto res = future.get();
  if (!res->success) {
    return res->message.empty() ? "アーム操作に失敗しました" : res->message;
  }
  return "";
}

std::string ArmWorker::Trigger() {
  return CallTriggerService(trigger_client_, "/auto_grasp/trigger");
}

std::string ArmWorker::ResetSearch() {
  return CallTriggerService(reset_client_, "/auto_grasp/reset_search");
}

}  // namespace umeonigiri_webnav
