// SPDX-License-Identifier: MIT
// Uses shared_node (spun by external executor) when provided, else owns a private node on thread_.
#ifndef UMEONIGIRI_WEBNAV_NAV_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_NAV_WORKER_HPP_

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <future>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

struct TourLeg {
  std::size_t start;
  std::size_t end;  // inclusive
};

// Groups consecutive pass-through (stop=false) waypoints with the terminating stop or final point.
std::vector<TourLeg> PartitionTourLegs(const std::vector<Waypoint>& waypoints);

class NavWorker : public NavSink {
 public:
  explicit NavWorker(rclcpp::Node::SharedPtr shared_node = nullptr)
      : shared_node_(std::move(shared_node)), owns_node_(shared_node_ == nullptr) {}
  ~NavWorker() override;

  NavWorker(const NavWorker&) = delete;
  NavWorker& operator=(const NavWorker&) = delete;

  void Start();
  void Stop();

  nlohmann::json Status() const override;
  void Submit(const std::vector<Waypoint>& waypoints) override;
  void Cancel() override;

 private:
  enum class Outcome { kSucceeded, kFailed, kCanceled, kRejected };

  struct TourJob {
    std::uint64_t id;
    std::vector<Waypoint> waypoints;
  };

  void Run();
  void RunTour(const TourJob& job);
  bool IsTourCanceled(std::uint64_t tour_id) const;
  void WaitUntilNav2Active();
  Outcome GoToPose(const Waypoint& waypoint, std::uint64_t tour_id);
  Outcome GoThroughPoses(const std::vector<Waypoint>& waypoints, std::size_t start_idx,
                         std::size_t end_idx, int& completed, std::uint64_t tour_id);
  geometry_msgs::msg::PoseStamped ToPoseStamped(const Waypoint& waypoint) const;
  void SetStatus(const nlohmann::json& patch);
  void SetTourStatus(std::uint64_t tour_id, const nlohmann::json& patch,
                     bool allow_if_canceled = false);
  bool WaitFor(std::chrono::milliseconds timeout);

  template <typename FutureT>
  rclcpp::FutureReturnCode WaitFuture(FutureT& future, std::chrono::milliseconds timeout) {
    if (owns_node_) {
      return rclcpp::spin_until_future_complete(node_, future, timeout);
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    constexpr auto kSlice = std::chrono::milliseconds(20);
    while (rclcpp::ok() && !stop_requested_.load()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready
                   ? rclcpp::FutureReturnCode::SUCCESS
                   : rclcpp::FutureReturnCode::TIMEOUT;
      }
      const auto remaining =
          std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
      const auto slice = std::max(std::chrono::milliseconds(1), std::min(kSlice, remaining));
      if (future.wait_for(slice) == std::future_status::ready) {
        return rclcpp::FutureReturnCode::SUCCESS;
      }
    }
    return rclcpp::FutureReturnCode::INTERRUPTED;
  }

  mutable std::mutex lock_;
  std::condition_variable wakeup_;
  std::deque<TourJob> queue_;
  std::atomic<bool> started_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<std::uint64_t> tour_seq_{0};
  std::atomic<std::uint64_t> canceled_up_to_{0};
  nlohmann::json status_ = nlohmann::json{{"state", "starting"},
                                          {"tour_id", 0},
                                          {"nav2_ready", false},
                                          {"waypoint_count", 0},
                                          {"current_waypoint", nullptr},
                                          {"completed_waypoints", 0},
                                          {"message", "ナビゲータを初期化しています..."}};

  // Accessed only by worker thread_.
  std::thread thread_;
  rclcpp::Node::SharedPtr shared_node_;
  bool owns_node_ = true;
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Client<nav2_msgs::action::NavigateThroughPoses>::SharedPtr through_client_;
  std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>>
      goal_handle_;
  std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateThroughPoses>>
      through_goal_handle_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_NAV_WORKER_HPP_
