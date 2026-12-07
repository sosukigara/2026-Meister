// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/nav_worker.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "lifecycle_msgs/srv/get_state.hpp"

namespace umeonigiri_webnav {
namespace {

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;

constexpr auto kNavigationWait = std::chrono::seconds(2);
constexpr auto kNavigationPoll = std::chrono::milliseconds(150);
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

void NavWorker::Start() { thread_ = std::thread([this] { Run(); }); }

void NavWorker::Stop() {
  stop_requested_.store(true);
  wakeup_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

nlohmann::json NavWorker::Status() const {
  std::lock_guard<std::mutex> lock(lock_);
  return status_;
}

void NavWorker::Submit(const std::vector<Waypoint>& waypoints) {
  // Clear prior cancel flag before queueing so new goals are not immediately canceled.
  cancel_requested_.store(false);
  {
    std::lock_guard<std::mutex> lock(lock_);
    queue_.push_back(waypoints);
  }
  wakeup_.notify_one();
}

void NavWorker::Cancel() { cancel_requested_.store(true); }

void NavWorker::SetStatus(const nlohmann::json& patch) {
  std::lock_guard<std::mutex> lock(lock_);
  status_.update(patch);
}

bool NavWorker::WaitFor(std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(lock_);
  return !wakeup_.wait_for(lock, timeout,
                           [this] { return stop_requested_.load(); });
}

void NavWorker::Run() {
  node_ = std::make_shared<rclcpp::Node>("umeonigiri_webnav_commander");
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  through_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
      node_, "navigate_through_poses");

  SetStatus({{"message", "Nav2の起動を待っています..."}});
  WaitUntilNav2Active();
  if (stop_requested_.load()) {
    return;
  }
  SetStatus({{"state", "idle"}, {"nav2_ready", true}, {"message", "待機中"}});

  while (!stop_requested_.load()) {
    std::vector<Waypoint> tour;
    {
      std::unique_lock<std::mutex> lock(lock_);
      wakeup_.wait(lock, [this] { return stop_requested_.load() || !queue_.empty(); });
      if (stop_requested_.load()) {
        return;
      }
      tour = std::move(queue_.front());
      queue_.pop_front();
    }
    RunTour(tour);
  }
}

void NavWorker::WaitUntilNav2Active() {
  // map->odom is provided by slam_toolbox; wait only for bt_navigator (no AMCL at startup).
  auto client =
      node_->create_client<lifecycle_msgs::srv::GetState>("bt_navigator/get_state");
  bool logged_wait = false;
  while (rclcpp::ok() && !stop_requested_.load()) {
    if (!client->wait_for_service(std::chrono::milliseconds(200))) {
      if (!logged_wait) {
        RCLCPP_INFO(node_->get_logger(), "bt_navigator/get_state を待っています...");
        logged_wait = true;
      }
      continue;
    }
    auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    auto future = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future, kNavigationWait) ==
            rclcpp::FutureReturnCode::SUCCESS &&
        future.get()->current_state.label == "active") {
      RCLCPP_INFO(node_->get_logger(), "Nav2 が起動しました");
      return;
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

NavWorker::Outcome NavWorker::GoToPose(const Waypoint& waypoint) {
  while (rclcpp::ok() && !stop_requested_.load() && !cancel_requested_.load()) {
    if (nav_client_->action_server_is_ready()) {
      break;
    }
    nav_client_->wait_for_action_server(kActionServerWait);
  }
  if (!rclcpp::ok() || stop_requested_.load() || cancel_requested_.load()) {
    return Outcome::kCanceled;
  }

  NavigateToPose::Goal goal;
  goal.pose = ToPoseStamped(waypoint);
  auto goal_future = nav_client_->async_send_goal(goal);
  if (rclcpp::spin_until_future_complete(node_, goal_future, kGoalResponseWait) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    return Outcome::kFailed;
  }
  goal_handle_ = goal_future.get();
  if (!goal_handle_) {
    return Outcome::kRejected;
  }

  auto result_future = nav_client_->async_get_result(goal_handle_);
  bool cancel_sent = false;
  while (rclcpp::ok() && !stop_requested_.load()) {
    if (rclcpp::spin_until_future_complete(node_, result_future, kResultPoll) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      break;
    }
    if (cancel_requested_.load() && !cancel_sent) {
      auto cancel_future = nav_client_->async_cancel_goal(goal_handle_);
      rclcpp::spin_until_future_complete(node_, cancel_future, kCancelResponseWait);
      cancel_sent = true;
    }
  }
  if (stop_requested_.load() && !cancel_sent && rclcpp::ok()) {
    auto cancel_future = nav_client_->async_cancel_goal(goal_handle_);
    rclcpp::spin_until_future_complete(node_, cancel_future, std::chrono::milliseconds(500));
  }
  if (!rclcpp::ok() || stop_requested_.load() || cancel_requested_.load()) {
    // Prefer explicit cancel flag over result code if cancel was requested mid-flight.
    return Outcome::kCanceled;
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
    std::size_t end_idx, int& completed) {
  while (rclcpp::ok() && !stop_requested_.load() && !cancel_requested_.load()) {
    if (through_client_->action_server_is_ready()) {
      break;
    }
    through_client_->wait_for_action_server(kActionServerWait);
  }
  if (!rclcpp::ok() || stop_requested_.load() || cancel_requested_.load()) {
    return Outcome::kCanceled;
  }

  NavigateThroughPoses::Goal goal;
  goal.poses.reserve(end_idx - start_idx + 1);
  for (std::size_t i = start_idx; i <= end_idx; ++i) {
    goal.poses.push_back(ToPoseStamped(waypoints[i]));
  }

  const int leg_len = static_cast<int>(end_idx - start_idx + 1);
  auto leg_passed = std::make_shared<int>(0);
  auto options = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
  options.feedback_callback =
      [this, start_idx, leg_len, leg_passed](
          rclcpp_action::ClientGoalHandle<NavigateThroughPoses>::SharedPtr,
          const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback) {
        if (!feedback || stop_requested_.load()) {
          return;
        }
        const int remaining = static_cast<int>(feedback->number_of_poses_remaining);
        const int passed = std::clamp(leg_len - remaining, 0, leg_len - 1);
        if (passed > *leg_passed) {
          *leg_passed = passed;
          const int done = static_cast<int>(start_idx) + passed;
          const bool is_last = (passed == leg_len - 1);
          SetStatus({{"current_waypoint", done},
                     {"completed_waypoints", done},
                     {"message", "地点 " + std::to_string(done + 1) +
                                     (is_last ? " へ移動中..." : " を通過中...")}});
        }
      };

  auto goal_future = through_client_->async_send_goal(goal, options);
  if (rclcpp::spin_until_future_complete(node_, goal_future, kGoalResponseWait) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    return Outcome::kFailed;
  }
  through_goal_handle_ = goal_future.get();
  if (!through_goal_handle_) {
    return Outcome::kRejected;
  }

  auto result_future = through_client_->async_get_result(through_goal_handle_);
  bool cancel_sent = false;
  while (rclcpp::ok() && !stop_requested_.load()) {
    if (rclcpp::spin_until_future_complete(node_, result_future, kResultPoll) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      break;
    }
    if (cancel_requested_.load() && !cancel_sent) {
      auto cancel_future = through_client_->async_cancel_goal(through_goal_handle_);
      rclcpp::spin_until_future_complete(node_, cancel_future, kCancelResponseWait);
      cancel_sent = true;
    }
  }
  if (stop_requested_.load() && !cancel_sent && rclcpp::ok()) {
    auto cancel_future = through_client_->async_cancel_goal(through_goal_handle_);
    rclcpp::spin_until_future_complete(node_, cancel_future, std::chrono::milliseconds(500));
  }
  completed = static_cast<int>(start_idx) + *leg_passed;
  if (!rclcpp::ok() || stop_requested_.load() || cancel_requested_.load()) {
    return Outcome::kCanceled;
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

void NavWorker::RunTour(const std::vector<Waypoint>& waypoints) {
  const std::string count = std::to_string(waypoints.size());
  int completed = 0;
  SetStatus({{"state", "sending"},
             {"waypoint_count", static_cast<int>(waypoints.size())},
             {"current_waypoint", 0},
             {"completed_waypoints", 0},
             {"message", count + " 地点へのルートを送信中..."}});
  SetStatus({{"state", "navigating"}, {"message", "移動中..."}});

  Outcome outcome = Outcome::kFailed;
  for (const TourLeg& leg : PartitionTourLegs(waypoints)) {
    if (cancel_requested_.load() || stop_requested_.load()) {
      break;
    }
    const bool is_through = (leg.end > leg.start);
    SetStatus({{"current_waypoint", static_cast<int>(leg.start)},
               {"completed_waypoints", completed},
               {"message", "地点 " + std::to_string(leg.start + 1) +
                               (is_through ? " を通過中..." : " へ移動中...")}});
    outcome = is_through ? GoThroughPoses(waypoints, leg.start, leg.end, completed)
                         : GoToPose(waypoints[leg.start]);
    if (cancel_requested_.load() || outcome != Outcome::kSucceeded) {
      break;
    }
    completed = static_cast<int>(leg.end + 1);
    SetStatus({{"completed_waypoints", completed}});
  }

  if (cancel_requested_.load() || stop_requested_.load()) {
    SetStatus({{"state", "canceled"},
               {"completed_waypoints", completed},
               {"message", "停止しました"}});
  } else if (outcome == Outcome::kSucceeded) {
    SetStatus({{"state", "succeeded"},
               {"completed_waypoints", completed},
               {"message", "全地点に到着しました"}});
  } else {
    SetStatus({{"state", "failed"},
               {"completed_waypoints", completed},
               {"message", "ナビゲーションに失敗しました"}});
  }
}

}  // namespace umeonigiri_webnav
