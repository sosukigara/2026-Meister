// SPDX-License-Identifier: MIT
// Single-thread node ownership: only worker thread_ spins node_ via spin_until_future_complete.
#ifndef UMEONIGIRI_WEBNAV_NAV_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_NAV_WORKER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

class NavWorker : public NavSink {
 public:
  NavWorker() = default;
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

  void Run();
  void RunTour(const std::vector<Waypoint>& waypoints);
  void WaitUntilNav2Active();
  Outcome GoToPose(const Waypoint& waypoint);
  geometry_msgs::msg::PoseStamped ToPoseStamped(const Waypoint& waypoint) const;
  void SetStatus(const nlohmann::json& patch);
  bool WaitFor(std::chrono::milliseconds timeout);

  mutable std::mutex lock_;
  std::condition_variable wakeup_;
  std::deque<std::vector<Waypoint>> queue_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> cancel_requested_{false};
  nlohmann::json status_ = nlohmann::json{{"state", "starting"},
                                          {"nav2_ready", false},
                                          {"waypoint_count", 0},
                                          {"current_waypoint", nullptr},
                                          {"completed_waypoints", 0},
                                          {"message", "ナビゲータを初期化しています..."}};

  // Accessed only by worker thread_.
  std::thread thread_;
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client_;
  std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>>
      goal_handle_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_NAV_WORKER_HPP_
