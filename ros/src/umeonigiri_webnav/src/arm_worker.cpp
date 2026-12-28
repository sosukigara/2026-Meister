// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/arm_worker.hpp"

#include <algorithm>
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

rclcpp::ExecutorOptions MakeExecutorOptions(const rclcpp::Node::SharedPtr& node) {
  rclcpp::ExecutorOptions opts;
  if (node) {
    opts.context = node->get_node_base_interface()->get_context();
  }
  return opts;
}

}  // namespace

ArmWorker::ArmWorker(NavSink* nav_sink, rclcpp::Node::SharedPtr shared_node)
    : nav_sink_(nav_sink),
      node_(shared_node ? shared_node
                        : std::make_shared<rclcpp::Node>("umeonigiri_webnav_arm")),
      owns_executor_(shared_node == nullptr) {
  state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/auto_grasp/state", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        bool should_cancel_nav = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const std::string base = BaseStateOf(msg->data);
          const bool now_halting = (base == "STOPPING" || base == "PRE_GRASP");
          const bool was_halting = (last_base_state_ == "STOPPING" || last_base_state_ == "PRE_GRASP");
          if (stop_on_detect_ && now_halting && !was_halting) {
            should_cancel_nav = true;
          }
          last_base_state_ = base;
          state_ = msg->data;
          has_state_ = true;
          last_update_ = std::chrono::steady_clock::now();
        }
        // Halt active Nav2 driving when arm locks onto an object during patrol.
        if (should_cancel_nav && nav_sink_ != nullptr) {
          nav_sink_->Cancel();
        }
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
        bool should_cancel_nav = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!parsed.is_discarded() && parsed.is_object()) {
            telemetry_ = std::move(parsed);
            if (telemetry_.contains("stop_on_detect") &&
                telemetry_["stop_on_detect"].is_boolean()) {
              stop_on_detect_ = telemetry_["stop_on_detect"].get<bool>();
            }
            if (telemetry_.contains("state") && telemetry_["state"].is_string()) {
              state_ = telemetry_["state"].get<std::string>();
              const std::string base = BaseStateOf(state_);
              const bool now_halting = (base == "STOPPING" || base == "PRE_GRASP");
              const bool was_halting =
                  (last_base_state_ == "STOPPING" || last_base_state_ == "PRE_GRASP");
              if (stop_on_detect_ && now_halting && !was_halting) {
                should_cancel_nav = true;
              }
              last_base_state_ = base;
              has_state_ = true;
            }
          }
          last_update_ = std::chrono::steady_clock::now();
        }
        if (should_cancel_nav && nav_sink_ != nullptr) {
          nav_sink_->Cancel();
        }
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
  stop_on_detect_client_ =
      node_->create_client<std_srvs::srv::SetBool>("/auto_grasp/set_stop_on_detect");
  manual_ = std::make_unique<ManualArmController>(node_);
  if (owns_executor_) {
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(
        MakeExecutorOptions(node_));
    executor_->add_node(node_);
  }
}

ArmWorker::~ArmWorker() { Stop(); }

void ArmWorker::Start() {
  if (started_.exchange(true)) return;
  if (owns_executor_ && executor_) {
    thread_ = std::thread([this] { executor_->spin(); });
  }
}

void ArmWorker::Stop() {
  started_.store(false);
  if (owns_executor_ && executor_) {
    executor_->cancel();
    if (thread_.joinable()) {
      thread_.join();
    }
    executor_.reset();
  }
  state_sub_.reset();
  target_sub_.reset();
  telemetry_sub_.reset();
  grasp_result_sub_.reset();
  if (manual_) manual_->Stop();
}

nlohmann::json ArmWorker::ManualStatus() const {
  return manual_ ? manual_->Status() : nlohmann::json{{"available", false}};
}

std::string ArmWorker::ManualApply(const nlohmann::json& target) {
  return manual_ ? manual_->Apply(target) : "手動アーム操作は利用できません";
}

std::string ArmWorker::ManualStop() {
  return manual_ ? manual_->StopMotion() : "手動アーム操作は利用できません";
}

nlohmann::json ArmWorker::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  double age_s = -1.0;
  if (has_state_) {
    age_s = std::max(0.0, std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - last_update_)
                              .count());
  }
  return nlohmann::json{
      {"available", has_state_},
      {"stop_on_detect", stop_on_detect_},
      {"state", state_},
      {"base_state", BaseStateOf(state_)},
      {"active_target", active_target_},
      {"telemetry", telemetry_},
      {"last_grasp_result", last_grasp_result_},
      {"updated_age_s", age_s},
  };
}

std::string ArmWorker::SetStopOnDetect(bool enabled) {
  if (!stop_on_detect_client_->wait_for_service(kServiceWait)) {
    return "アームサービス /auto_grasp/set_stop_on_detect が起動していません";
  }
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = enabled;
  auto future = stop_on_detect_client_->async_send_request(req);
  if (future.wait_for(kServiceCallTimeout) != std::future_status::ready) {
    stop_on_detect_client_->remove_pending_request(future);
    return "アーム設定の切り替えがタイムアウトしました";
  }
  const auto res = future.get();
  if (!res || !res->success) {
    return (!res || res->message.empty()) ? "アーム設定の切り替えに失敗しました" : res->message;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_on_detect_ = enabled;
  }
  return "";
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
    client->remove_pending_request(future);
    return std::string("アームサービス ") + name + " がタイムアウトしました";
  }
  const auto res = future.get();
  if (!res || !res->success) {
    return (!res || res->message.empty()) ? "アーム操作に失敗しました" : res->message;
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
