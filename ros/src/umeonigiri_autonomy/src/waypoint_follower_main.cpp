// SPDX-License-Identifier: MIT
#include <csignal>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <nav2_msgs/action/navigate_to_pose.hpp>

#include "umeonigiri_autonomy/waypoint_tour.hpp"

namespace {
volatile std::sig_atomic_t g_interrupted = 0;

void HandleSigint(int) { g_interrupted = 1; }

using NavigateToPose = nav2_msgs::action::NavigateToPose;

/// Goal acceptance timeout [s].
constexpr auto kGoalResponseTimeout = std::chrono::seconds(10);

}  // namespace

int main(int argc, char** argv) {
  rclcpp::InitOptions init_options;
  init_options.shutdown_on_signal = false;
  rclcpp::init(argc, argv, init_options);
  std::signal(SIGINT, HandleSigint);
  auto node = std::make_shared<rclcpp::Node>("waypoint_follower");
  auto client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");

  if (!client->wait_for_action_server(std::chrono::seconds(30)) || g_interrupted) {
    std::fprintf(stderr, "ERROR: navigate_to_pose action server not available\n");
    rclcpp::shutdown();
    return 1;
  }

  const auto& waypoints = umeonigiri_autonomy::TourWaypoints();
  for (std::size_t i = 0; i < waypoints.size() && rclcpp::ok() && !g_interrupted; ++i) {
    const auto& waypoint = waypoints[i];
    std::printf("\n[%zu/%zu] Navigating to %s (%.1f, %.1f)...\n", i + 1, waypoints.size(),
                waypoint.label, waypoint.x, waypoint.y);

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node->now();
    goal.pose.pose.position.x = waypoint.x;
    goal.pose.pose.position.y = waypoint.y;
    goal.pose.pose.orientation.z = std::sin(waypoint.yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(waypoint.yaw / 2.0);

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions send_options;
    send_options.feedback_callback =
        [](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr,
           const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
          std::printf("  Distance remaining: %.2f m\r", feedback->distance_remaining);
          std::fflush(stdout);
        };

    // Must spin executor while waiting for goal future so action responses are delivered.
    auto goal_future = client->async_send_goal(goal, send_options);
    auto goal_rc = rclcpp::FutureReturnCode::TIMEOUT;
    const auto goal_deadline = std::chrono::steady_clock::now() + kGoalResponseTimeout;
    while (!g_interrupted && goal_rc == rclcpp::FutureReturnCode::TIMEOUT &&
           std::chrono::steady_clock::now() < goal_deadline) {
      goal_rc = rclcpp::spin_until_future_complete(
          node, goal_future, std::chrono::milliseconds(100));
    }
    if (goal_rc != rclcpp::FutureReturnCode::SUCCESS) {
      if (g_interrupted || !rclcpp::ok() || goal_rc == rclcpp::FutureReturnCode::INTERRUPTED) {
        std::printf("\nWaypoint tour interrupted.\n");
        rclcpp::shutdown();
        return 1;
      }
      std::fprintf(stderr, "  goal request timed out, skipping...\n");
      continue;
    }
    auto handle = goal_future.get();
    if (handle == nullptr) {
      std::fprintf(stderr, "  goal rejected, skipping...\n");
      continue;
    }

    auto result_future = client->async_get_result(handle);
    auto result_rc = rclcpp::FutureReturnCode::TIMEOUT;
    while (!g_interrupted && result_rc == rclcpp::FutureReturnCode::TIMEOUT) {
      result_rc = rclcpp::spin_until_future_complete(
          node, result_future, std::chrono::milliseconds(100));
    }
    if (g_interrupted || result_rc != rclcpp::FutureReturnCode::SUCCESS) {
      // Keep the ROS context alive until Nav2 acknowledges cancellation.
      auto cancel_future = client->async_cancel_goal(handle);
      rclcpp::spin_until_future_complete(node, cancel_future, std::chrono::seconds(2));
      std::printf("\nWaypoint tour interrupted.\n");
      rclcpp::shutdown();
      return 1;
    }
    const auto result = result_future.get();

    switch (umeonigiri_autonomy::ActionForResult(static_cast<int>(result.code))) {
      case umeonigiri_autonomy::TourAction::kNext:
        std::printf("  Reached %s!\n", waypoint.label);
        break;
      case umeonigiri_autonomy::TourAction::kStop:
        std::printf("  Navigation to %s was canceled.\n", waypoint.label);
        std::printf("\nWaypoint tour canceled.\n");
        rclcpp::shutdown();
        return 0;
      case umeonigiri_autonomy::TourAction::kSkip:
        std::printf("  Failed to reach %s (result code %d), skipping...\n",
                    waypoint.label, static_cast<int>(result.code));
        break;
    }
  }

  if (g_interrupted) {
    std::printf("\nWaypoint tour interrupted.\n");
    rclcpp::shutdown();
    return 1;
  }
  std::printf("\nWaypoint tour complete!\n");
  rclcpp::shutdown();
  return 0;
}
