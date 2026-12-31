// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/nav_worker.hpp"

#include <algorithm>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <utility>

#include "lifecycle_msgs/srv/get_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace umeonigiri_webnav {
namespace {

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;

constexpr auto kNavigationWait = std::chrono::seconds(2);
// Poll fast enough that startup readiness detection does not add a visible delay.
constexpr auto kNavigationPoll = std::chrono::milliseconds(25);
constexpr auto kActionServerWait = std::chrono::milliseconds(200);
constexpr auto kResultPoll = std::chrono::milliseconds(10);
// Bound waits so an unresponsive server cannot hang Stop().
constexpr auto kGoalResponseWait = std::chrono::seconds(5);
constexpr auto kCancelResponseWait = std::chrono::seconds(5);

}  // namespace

std::vector<TourLeg> PartitionTourLegs(const std::vector<Waypoint>& waypoints) {
  std::vector<TourLeg> legs;
  std::size_t idx = 0;
  while (idx < waypoints.size()) {
    const std::size_t start = idx;
    while (idx + 1 < waypoints.size() && !waypoints[idx].stop) {
      ++idx;
    }
    legs.push_back(TourLeg{start, idx});
    ++idx;
  }
  return legs;
}

NavWorker::~NavWorker() { Stop(); }

void NavWorker::Start() {
  if (started_.exchange(true)) {
    return;
  }
  stop_requested_.store(false);
  thread_ = std::thread([this] { Run(); });
}

void NavWorker::Stop() {
  stop_requested_.store(true);
  canceled_up_to_.store(tour_seq_.load());
  wakeup_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
  started_.store(false);
}

bool NavWorker::IsTourCanceled(std::uint64_t tour_id) const {
  return stop_requested_.load() || canceled_up_to_.load() >= tour_id;
}

nlohmann::json NavWorker::Status() const {
  std::lock_guard<std::mutex> lock(lock_);
  return status_;
}

void NavWorker::Submit(const std::vector<Waypoint>& waypoints) {
  {
    std::lock_guard<std::mutex> lock(lock_);
    const std::uint64_t id = tour_seq_.fetch_add(1) + 1;
    canceled_up_to_.store(id - 1);
    queue_.clear();
    queue_.push_back(TourJob{id, waypoints});
    status_.update({{"state", "queued"},
                    {"tour_id", id},
                    {"waypoint_count", static_cast<int>(waypoints.size())},
                    {"current_waypoint", 0},
                    {"completed_waypoints", 0},
                    {"message", "ルートを待機中..."}});
  }
  wakeup_.notify_one();
}

void NavWorker::Cancel() {
  std::lock_guard<std::mutex> lock(lock_);
  canceled_up_to_.store(tour_seq_.load());
  queue_.clear();
  const std::string st = status_.value("state", "");
  if (st == "queued" || st == "sending" || st == "navigating") {
    status_["state"] = "canceled";
    status_["message"] = "停止しました";
  }
}

void NavWorker::SetStatus(const nlohmann::json& patch) {
  std::lock_guard<std::mutex> lock(lock_);
  status_.update(patch);
}

void NavWorker::SetTourStatus(std::uint64_t tour_id, const nlohmann::json& patch,
                              bool allow_if_canceled) {
  std::lock_guard<std::mutex> lock(lock_);
  if (tour_seq_.load() != tour_id) {
    return;
  }
  if (!allow_if_canceled && IsTourCanceled(tour_id)) {
    return;
  }
  status_.update(patch);
}

bool NavWorker::WaitFor(std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(lock_);
  return !wakeup_.wait_for(lock, timeout,
                           [this] { return stop_requested_.load(); });
}

void NavWorker::Run() {
  // Release ROS handles before Run() exits so teardown never runs after rclcpp::shutdown().
  struct RosCleanup {
    NavWorker* self;
    ~RosCleanup() {
      self->goal_handle_.reset();
      self->through_goal_handle_.reset();
      self->nav_client_.reset();
      self->through_client_.reset();
      self->node_.reset();
    }
  } cleanup{this};

  node_ = shared_node_ ? shared_node_
                       : std::make_shared<rclcpp::Node>("umeonigiri_webnav_commander");
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  through_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
      node_, "navigate_through_poses");

  {
    std::lock_guard<std::mutex> lock(lock_);
    if (queue_.empty() && tour_seq_.load() == 0) {
      status_.update({{"message", "Nav2の起動を待っています..."}});
    }
  }
  WaitUntilNav2Active();
  if (stop_requested_.load()) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(lock_);
    status_["nav2_ready"] = true;
    if (queue_.empty() && tour_seq_.load() == 0) {
      status_.update({{"state", "idle"}, {"message", "待機中"}});
    }
  }

  while (!stop_requested_.load()) {
    TourJob job;
    {
      std::unique_lock<std::mutex> lock(lock_);
      wakeup_.wait(lock, [this] { return stop_requested_.load() || !queue_.empty(); });
      if (stop_requested_.load()) {
        return;
      }
      job = std::move(queue_.front());
      queue_.pop_front();
    }
    if (IsTourCanceled(job.id)) {
      continue;
    }
    RunTour(job);
  }
}

void NavWorker::WaitUntilNav2Active() {
  // bt_navigator turns active before velocity_smoother/map_saver finish. Requiring the
  // lifecycle manager's is_active (true only after every managed node + bond is up)
  // closes that window so the Web UI does not report ready too early. Sim uses
  // lifecycle_manager_navigation; the real stack uses lifecycle_manager.
  auto bt_client =
      node_->create_client<lifecycle_msgs::srv::GetState>("bt_navigator/get_state");
  auto sim_manager =
      node_->create_client<std_srvs::srv::Trigger>("lifecycle_manager_navigation/is_active");
  auto real_manager =
      node_->create_client<std_srvs::srv::Trigger>("lifecycle_manager/is_active");
  auto try_manager = [&](const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client) {
    if (!client->wait_for_service(std::chrono::milliseconds(50))) {
      return false;
    }
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto future = client->async_send_request(request);
    const auto rc = WaitFuture(future, kNavigationWait);
    if (rc == rclcpp::FutureReturnCode::SUCCESS) {
      return future.get()->success;
    }
    client->remove_pending_request(future);
    return false;
  };
  bool logged_wait = false;
  bool logged_manager = false;
  bool bt_active = false;
  while (rclcpp::ok() && !stop_requested_.load()) {
    if (!bt_active) {
      if (!bt_client->wait_for_service(std::chrono::milliseconds(200))) {
        if (!logged_wait) {
          RCLCPP_INFO(node_->get_logger(), "Waiting for bt_navigator/get_state...");
          logged_wait = true;
        }
        continue;
      }
      auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
      auto future = bt_client->async_send_request(request);
      const auto rc = WaitFuture(future, kNavigationWait);
      if (rc == rclcpp::FutureReturnCode::SUCCESS) {
        bt_active = future.get()->current_state.label == "active";
      } else {
        bt_client->remove_pending_request(future);
      }
      if (!bt_active) {
        WaitFor(kNavigationPoll);
        continue;
      }
    }
    if (try_manager(sim_manager) || try_manager(real_manager)) {
      RCLCPP_INFO(node_->get_logger(), "Nav2 is active");
      return;
    }
    if (!logged_manager) {
      RCLCPP_INFO(node_->get_logger(), "Waiting for Nav2 lifecycle manager to become active...");
      logged_manager = true;
    }
    WaitFor(kNavigationPoll);
  }
}

geometry_msgs::msg::PoseStamped NavWorker::ToPoseStamped(
    const Waypoint& waypoint) const {
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = node_->get_clock()->now();
  pose.pose.position.x = waypoint.x;
  pose.pose.position.y = waypoint.y;
  pose.pose.orientation.z = std::sin(waypoint.yaw / 2.0);
  pose.pose.orientation.w = std::cos(waypoint.yaw / 2.0);
  return pose;
}

NavWorker::Outcome NavWorker::GoToPose(const Waypoint& waypoint, std::uint64_t tour_id) {
  while (rclcpp::ok() && !IsTourCanceled(tour_id)) {
    if (nav_client_->action_server_is_ready()) {
      break;
    }
    nav_client_->wait_for_action_server(kActionServerWait);
  }
  if (!rclcpp::ok() || IsTourCanceled(tour_id)) {
    return Outcome::kCanceled;
  }

  NavigateToPose::Goal goal;
  goal.pose = ToPoseStamped(waypoint);
  auto goal_future = nav_client_->async_send_goal(goal);
  const auto goal_deadline = std::chrono::steady_clock::now() + kGoalResponseWait;
  bool goal_ready = false;
  while (rclcpp::ok() && !IsTourCanceled(tour_id)) {
    if (WaitFuture(goal_future, kResultPoll) == rclcpp::FutureReturnCode::SUCCESS) {
      goal_ready = true;
      break;
    }
    if (std::chrono::steady_clock::now() >= goal_deadline) {
      break;
    }
  }
  if (!goal_ready) {
    if (rclcpp::ok()) {
      auto cancel_future = nav_client_->async_cancel_all_goals();
      WaitFuture(cancel_future, std::chrono::milliseconds(500));
    }
    return IsTourCanceled(tour_id) ? Outcome::kCanceled : Outcome::kFailed;
  }
  goal_handle_ = goal_future.get();
  if (!goal_handle_) {
    return Outcome::kRejected;
  }
  if (IsTourCanceled(tour_id)) {
    auto cancel_future = nav_client_->async_cancel_goal(goal_handle_);
    WaitFuture(cancel_future, std::chrono::milliseconds(500));
    return Outcome::kCanceled;
  }
  SetTourStatus(tour_id, {{"state", "navigating"}, {"message", "移動中..."}});

  auto result_future = nav_client_->async_get_result(goal_handle_);
  bool cancel_sent = false;
  std::chrono::steady_clock::time_point cancel_deadline{};
  while (rclcpp::ok() && !stop_requested_.load()) {
    if (WaitFuture(result_future, kResultPoll) == rclcpp::FutureReturnCode::SUCCESS) {
      break;
    }
    if (IsTourCanceled(tour_id) && !cancel_sent) {
      auto cancel_future = nav_client_->async_cancel_goal(goal_handle_);
      WaitFuture(cancel_future, kCancelResponseWait);
      cancel_sent = true;
      cancel_deadline = std::chrono::steady_clock::now() + kCancelResponseWait;
    } else if (cancel_sent && std::chrono::steady_clock::now() >= cancel_deadline) {
      break;
    }
  }
  if (stop_requested_.load() && !cancel_sent && rclcpp::ok()) {
    auto cancel_future = nav_client_->async_cancel_goal(goal_handle_);
    WaitFuture(cancel_future, std::chrono::milliseconds(500));
  }
  if (!rclcpp::ok() || IsTourCanceled(tour_id)) {
    // Prefer explicit cancel flag over result code if cancel was requested mid-flight.
    return Outcome::kCanceled;
  }
  if (result_future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    return Outcome::kFailed;
  }
  switch (result_future.get().code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      return Outcome::kSucceeded;
    case rclcpp_action::ResultCode::CANCELED:
      return Outcome::kCanceled;
    default:
      return Outcome::kFailed;
  }
}

NavWorker::Outcome NavWorker::GoThroughPoses(
    const std::vector<Waypoint>& waypoints, std::size_t start_idx,
    std::size_t end_idx, int& completed, std::uint64_t tour_id) {
  while (rclcpp::ok() && !IsTourCanceled(tour_id)) {
    if (through_client_->action_server_is_ready()) {
      break;
    }
    through_client_->wait_for_action_server(kActionServerWait);
  }
  if (!rclcpp::ok() || IsTourCanceled(tour_id)) {
    return Outcome::kCanceled;
  }

  NavigateThroughPoses::Goal goal;
  goal.poses.reserve(end_idx - start_idx + 1);
  for (std::size_t i = start_idx; i <= end_idx; ++i) {
    goal.poses.push_back(ToPoseStamped(waypoints[i]));
  }

  const int leg_len = static_cast<int>(end_idx - start_idx + 1);
  auto leg_passed = std::make_shared<std::atomic<int>>(0);
  auto options = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
  options.feedback_callback =
      [this, start_idx, leg_len, leg_passed, tour_id](
          rclcpp_action::ClientGoalHandle<NavigateThroughPoses>::SharedPtr,
          const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback) {
        if (!feedback || IsTourCanceled(tour_id)) {
          return;
        }
        const int remaining = static_cast<int>(feedback->number_of_poses_remaining);
        const int passed = std::clamp(leg_len - remaining, 0, leg_len - 1);
        int prev = leg_passed->load(std::memory_order_relaxed);
        while (passed > prev &&
               !leg_passed->compare_exchange_weak(prev, passed, std::memory_order_relaxed)) {}
        if (passed > prev) {
          const int done = static_cast<int>(start_idx) + passed;
          const bool is_last = (passed == leg_len - 1);
          SetTourStatus(tour_id,
                        {{"current_waypoint", done},
                         {"completed_waypoints", done},
                         {"message", "地点 " + std::to_string(done + 1) +
                                         (is_last ? " へ移動中..." : " を通過中...")}});
        }
      };

  auto goal_future = through_client_->async_send_goal(goal, options);
  const auto goal_deadline = std::chrono::steady_clock::now() + kGoalResponseWait;
  bool goal_ready = false;
  while (rclcpp::ok() && !IsTourCanceled(tour_id)) {
    if (WaitFuture(goal_future, kResultPoll) == rclcpp::FutureReturnCode::SUCCESS) {
      goal_ready = true;
      break;
    }
    if (std::chrono::steady_clock::now() >= goal_deadline) {
      break;
    }
  }
  if (!goal_ready) {
    if (rclcpp::ok()) {
      auto cancel_future = through_client_->async_cancel_all_goals();
      WaitFuture(cancel_future, std::chrono::milliseconds(500));
    }
    return IsTourCanceled(tour_id) ? Outcome::kCanceled : Outcome::kFailed;
  }
  through_goal_handle_ = goal_future.get();
  if (!through_goal_handle_) {
    return Outcome::kRejected;
  }
  if (IsTourCanceled(tour_id)) {
    auto cancel_future = through_client_->async_cancel_goal(through_goal_handle_);
    WaitFuture(cancel_future, std::chrono::milliseconds(500));
    return Outcome::kCanceled;
  }
  SetTourStatus(tour_id, {{"state", "navigating"}, {"message", "移動中..."}});

  auto result_future = through_client_->async_get_result(through_goal_handle_);
  bool cancel_sent = false;
  std::chrono::steady_clock::time_point cancel_deadline{};
  while (rclcpp::ok() && !stop_requested_.load()) {
    if (WaitFuture(result_future, kResultPoll) == rclcpp::FutureReturnCode::SUCCESS) {
      break;
    }
    if (IsTourCanceled(tour_id) && !cancel_sent) {
      auto cancel_future = through_client_->async_cancel_goal(through_goal_handle_);
      WaitFuture(cancel_future, kCancelResponseWait);
      cancel_sent = true;
      cancel_deadline = std::chrono::steady_clock::now() + kCancelResponseWait;
    } else if (cancel_sent && std::chrono::steady_clock::now() >= cancel_deadline) {
      break;
    }
  }
  if (stop_requested_.load() && !cancel_sent && rclcpp::ok()) {
    auto cancel_future = through_client_->async_cancel_goal(through_goal_handle_);
    WaitFuture(cancel_future, std::chrono::milliseconds(500));
  }
  completed = static_cast<int>(start_idx) + leg_passed->load(std::memory_order_relaxed);
  if (!rclcpp::ok() || IsTourCanceled(tour_id)) {
    return Outcome::kCanceled;
  }
  if (result_future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    return Outcome::kFailed;
  }
  switch (result_future.get().code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      return Outcome::kSucceeded;
    case rclcpp_action::ResultCode::CANCELED:
      return Outcome::kCanceled;
    default:
      return Outcome::kFailed;
  }
}

void NavWorker::RunTour(const TourJob& job) {
  const auto& waypoints = job.waypoints;
  const std::string count = std::to_string(waypoints.size());
  int completed = 0;
  SetTourStatus(job.id, {{"state", "sending"},
                         {"tour_id", job.id},
                         {"waypoint_count", static_cast<int>(waypoints.size())},
                         {"current_waypoint", 0},
                         {"completed_waypoints", 0},
                         {"message", count + " 地点へのルートを送信中..."}});

  Outcome outcome = Outcome::kFailed;
  for (const TourLeg& leg : PartitionTourLegs(waypoints)) {
    if (IsTourCanceled(job.id)) {
      break;
    }
    const bool is_through = (leg.end > leg.start);
    SetTourStatus(job.id, {{"current_waypoint", static_cast<int>(leg.start)},
                           {"completed_waypoints", completed},
                           {"message", "地点 " + std::to_string(leg.start + 1) +
                                           (is_through ? " を通過中..." : " へ移動中...")}});
    outcome = is_through ? GoThroughPoses(waypoints, leg.start, leg.end, completed, job.id)
                         : GoToPose(waypoints[leg.start], job.id);
    if (IsTourCanceled(job.id) || outcome != Outcome::kSucceeded) {
      break;
    }
    completed = static_cast<int>(leg.end + 1);
    SetTourStatus(job.id, {{"completed_waypoints", completed}});
  }

  if (IsTourCanceled(job.id)) {
    SetTourStatus(job.id,
                  {{"state", "canceled"},
                   {"tour_id", job.id},
                   {"completed_waypoints", completed},
                   {"message", "停止しました"}},
                  /*allow_if_canceled=*/true);
  } else if (outcome == Outcome::kSucceeded) {
    SetTourStatus(job.id, {{"state", "succeeded"},
                           {"tour_id", job.id},
                           {"completed_waypoints", completed},
                           {"message", "全地点に到着しました"}});
  } else {
    SetTourStatus(job.id, {{"state", "failed"},
                           {"tour_id", job.id},
                           {"completed_waypoints", completed},
                           {"message", "ナビゲーションに失敗しました"}});
  }
}

}  // namespace umeonigiri_webnav
