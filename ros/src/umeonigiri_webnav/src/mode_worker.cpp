// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/mode_worker.hpp"

#include <cmath>
#include <ctime>
#include <filesystem>
#include <future>

#include "umeonigiri_webnav/map_store.hpp"

namespace umeonigiri_webnav {
namespace {

// Switch involves two lifecycle transitions (~40s); keep discovery wait short to avoid blocking HTTP.
constexpr auto kServiceWait = std::chrono::seconds(2);
constexpr auto kSwitchResponseWait = std::chrono::seconds(40);
constexpr auto kSaveResponseWait = std::chrono::seconds(20);
constexpr auto kModeResponseWait = std::chrono::seconds(2);

std::string TimestampNow() {
  const std::time_t now = std::time(nullptr);
  std::tm tm_local{};
  localtime_r(&now, &tm_local);
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d-%H%M%S", &tm_local);
  return buffer;
}

rclcpp::ExecutorOptions MakeExecutorOptions(const rclcpp::Node::SharedPtr& node) {
  rclcpp::ExecutorOptions opts;
  if (node) {
    opts.context = node->get_node_base_interface()->get_context();
  }
  return opts;
}

}  // namespace

ModeWorker::ModeWorker(const std::string& maps_dir,
                       rclcpp::Node::SharedPtr shared_node,
                       const std::string& builtin_maps_dir)
    : node_(shared_node ? shared_node
                        : std::make_shared<rclcpp::Node>("umeonigiri_webnav_mode")),
      owns_executor_(shared_node == nullptr) {
  maps_dir_ = maps_dir.empty()
                  ? node_->declare_parameter<std::string>("maps_dir", DefaultMapsDir())
                  : maps_dir;
  builtin_maps_dir_ =
      builtin_maps_dir.empty()
          ? node_->declare_parameter<std::string>("builtin_maps_dir", "")
          : builtin_maps_dir;
  world_ = node_->declare_parameter<std::string>("world", "");

  mode_client_ = node_->create_client<Trigger>("get_mode");
  switch_client_ = node_->create_client<Trigger>("switch_to_localization");
  mapping_client_ = node_->create_client<Trigger>("switch_to_mapping");
  save_client_ = node_->create_client<SaveMapService>("/map_saver/save_map");
  pose_publisher_ =
      node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/initialpose", 10);
  pose_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                         [this] { PoseBurstTick(); });
  // Stay paused at 0 Hz until SetInitialPose() queues a burst.
  pose_timer_->cancel();

  // Executor thread drives discovery; HTTP threads must not spin this node.
  if (owns_executor_) {
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(
        MakeExecutorOptions(node_));
    executor_->add_node(node_);
    spinner_ = std::thread([this] { executor_->spin(); });
  }
}

ModeWorker::~ModeWorker() { Stop(); }

void ModeWorker::Stop() {
  // Idempotent: always cancel and release pose_timer_ even in shared_node mode
  // (owns_executor_ == false) so the shared executor cannot invoke PoseBurstTick()
  // after ~ModeWorker().
  rclcpp::TimerBase::SharedPtr timer_to_cancel;
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    pose_burst_remaining_ = 0;
    timer_to_cancel = std::move(pose_timer_);
  }
  if (timer_to_cancel) {
    timer_to_cancel->cancel();
  }
  if (!spinner_.joinable()) {
    executor_.reset();
    return;
  }
  if (executor_) {
    executor_->cancel();
  }
  spinner_.join();
  executor_.reset();
}

bool ModeWorker::CallTrigger(const rclcpp::Client<Trigger>::SharedPtr& client,
                             std::string* message) {
  auto future = client->async_send_request(std::make_shared<Trigger::Request>());
  if (future.wait_for(kModeResponseWait) != std::future_status::ready) {
    client->remove_pending_request(future);
    *message = std::string(client->get_service_name()) + " が応答しません";
    return false;
  }
  // future.get() may only be called once.
  const auto response = future.get();
  *message = response->message;
  return response->success;
}

std::string ModeWorker::Mode() {
  // Non-blocking check so polling /api/mode never stalls HTTP threads when absent.
  if (!mode_client_->service_is_ready()) {
    return "unknown";
  }
  std::string message;
  if (!CallTrigger(mode_client_, &message)) {
    return "unknown";
  }
  return message;
}

std::string ModeWorker::SwitchToLocalization() {
  return SwitchVia(switch_client_, "switch_to_localization");
}

std::string ModeWorker::SwitchToMapping() {
  return SwitchVia(mapping_client_, "switch_to_mapping");
}

std::string ModeWorker::SwitchVia(const rclcpp::Client<Trigger>::SharedPtr& client,
                                  const char* name) {
  std::unique_lock<std::mutex> guard(busy_, std::try_to_lock);
  if (!guard.owns_lock()) {
    return "別の操作を実行中です";
  }
  if (!client->wait_for_service(kServiceWait)) {
    return std::string(name) + " が見つかりません";
  }
  auto future = client->async_send_request(std::make_shared<Trigger::Request>());
  if (future.wait_for(kSwitchResponseWait) != std::future_status::ready) {
    client->remove_pending_request(future);
    return std::string(name) + " が応答しません";
  }
  const auto response = future.get();
  if (response->success) {
    return {};
  }
  return response->message;
}

std::vector<std::string> ModeWorker::ListMaps() {
  // User-saved maps live outside install/ so `rm -rf install` never deletes them.
  return builtin_maps_dir_.empty() ? ListMapNames(maps_dir_)
                                   : ListMapNamesMerged(maps_dir_, builtin_maps_dir_);
}

std::string ModeWorker::SaveMap(const std::string& name) {
  if (!name.empty() && !IsValidMapName(name)) {
    return "invalid map name";
  }
  std::unique_lock<std::mutex> guard(busy_, std::try_to_lock);
  if (!guard.owns_lock()) {
    return "別の操作を実行中です";
  }
  const std::string resolved = MapNameOrDefault(name, world_, TimestampNow());

  std::error_code error;
  std::filesystem::create_directories(maps_dir_, error);
  if (error) {
    return "地図ディレクトリの作成に失敗しました: " + error.message();
  }
  const std::filesystem::path target =
      std::filesystem::absolute(std::filesystem::path(maps_dir_) / resolved, error);
  if (error) {
    return "地図パスの解決に失敗しました: " + error.message();
  }
  std::filesystem::create_directories(target.parent_path(), error);
  if (error) {
    return "地図ディレクトリの作成に失敗しました: " + error.message();
  }

  if (!save_client_->wait_for_service(kServiceWait)) {
    return "map_saver が見つかりません";
  }
  auto request = std::make_shared<SaveMapService::Request>();
  request->map_topic = "/map";
  // Pass raw path without file:// (map_saver passes map_url directly to ImageMagick).
  request->map_url = target.string();
  // Use png because ImageMagick in this environment lacks a PGM encode delegate.
  request->image_format = "png";
  request->map_mode = "trinary";
  request->free_thresh = 0.25f;
  request->occupied_thresh = 0.65f;
  auto future = save_client_->async_send_request(request);
  if (future.wait_for(kSaveResponseWait) != std::future_status::ready) {
    save_client_->remove_pending_request(future);
    return "map_saver が応答しません";
  }
  if (!future.get()->result) {
    return "地図の保存に失敗しました";
  }
  return {};
}

std::string ModeWorker::DeleteMap(const std::string& name) {
  if (!builtin_maps_dir_.empty() && MapExistsInDir(builtin_maps_dir_, name) &&
      !MapExistsInDir(maps_dir_, name)) {
    // Built-in maps are read-only; deleting them would break clean installs.
    return "builtin map cannot be deleted";
  }
  return DeleteMapFiles(maps_dir_, name);
}

void ModeWorker::SetInitialPose(double x, double y, double yaw) {
  geometry_msgs::msg::PoseWithCovarianceStamped message;
  message.header.frame_id = "map";
  message.header.stamp = node_->now();
  message.pose.pose.position.x = x;
  message.pose.pose.position.y = y;
  message.pose.pose.orientation.z = std::sin(yaw / 2.0);
  message.pose.pose.orientation.w = std::cos(yaw / 2.0);
  for (double& element : message.pose.covariance) {
    element = 0.0;
  }
  message.pose.covariance[0] = 0.25;
  message.pose.covariance[7] = 0.25;
  message.pose.covariance[35] = 0.07;
  // Queue an async burst (10 x 50 ms) so AMCL receives it even if still subscribing after
  // a mode switch, without blocking the HTTP thread for 0.5 s.
  // Keep TimerBase::reset() outside pose_mutex_ to avoid AB-BA lock inversion with PoseBurstTick().
  rclcpp::TimerBase::SharedPtr timer_copy;
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    pose_burst_msg_ = message;
    pose_burst_msg_.header.stamp = node_->now();
    pose_burst_remaining_ = 10;
    timer_copy = pose_timer_;
  }
  if (timer_copy && timer_copy->is_canceled()) {
    timer_copy->reset();
  }
}

void ModeWorker::PoseBurstTick() {
  std::lock_guard<std::mutex> lock(pose_mutex_);
  if (pose_burst_remaining_ <= 0) {
    if (pose_timer_ && !pose_timer_->is_canceled()) {
      pose_timer_->cancel();
    }
    return;
  }
  if (!rclcpp::ok() || !pose_publisher_) {
    pose_burst_remaining_ = 0;
    if (pose_timer_ && !pose_timer_->is_canceled()) {
      pose_timer_->cancel();
    }
    return;
  }
  pose_burst_msg_.header.stamp = node_->now();
  pose_publisher_->publish(pose_burst_msg_);
  --pose_burst_remaining_;
  if (pose_burst_remaining_ <= 0 && pose_timer_ && !pose_timer_->is_canceled()) {
    pose_timer_->cancel();
  }
}

}  // namespace umeonigiri_webnav
