// SPDX-License-Identifier: MIT
#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav2_msgs/srv/save_map.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

class ModeWorker : public ModeSink {
 public:
  explicit ModeWorker(const std::string& maps_dir = "",
                      rclcpp::Node::SharedPtr shared_node = nullptr,
                      const std::string& builtin_maps_dir = "");
  ~ModeWorker() override;

  ModeWorker(const ModeWorker&) = delete;
  ModeWorker& operator=(const ModeWorker&) = delete;

  // Call before rclcpp::shutdown().
  void Stop();

  std::string Mode() override;
  std::string SwitchToLocalization() override;
  std::string SwitchToMapping() override;
  std::vector<std::string> ListMaps() override;
  std::string SaveMap(const std::string& name) override;
  std::string DeleteMap(const std::string& name) override;
  void SetInitialPose(double x, double y, double yaw) override;

 private:
  using Trigger = std_srvs::srv::Trigger;
  // Avoids name collision with SaveMap().
  using SaveMapService = nav2_msgs::srv::SaveMap;

  bool CallTrigger(const rclcpp::Client<Trigger>::SharedPtr& client,
                   std::string* message);

  std::string SwitchVia(const rclcpp::Client<Trigger>::SharedPtr& client,
                        const char* name);
  void PoseBurstTick();

  rclcpp::Node::SharedPtr node_;
  bool owns_executor_ = true;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;
  // Serializes mode switch and map save operations.
  std::mutex busy_;
  std::string maps_dir_;
  std::string builtin_maps_dir_;
  std::string world_;
  rclcpp::Client<Trigger>::SharedPtr mode_client_;
  rclcpp::Client<Trigger>::SharedPtr switch_client_;
  rclcpp::Client<Trigger>::SharedPtr mapping_client_;
  rclcpp::Client<SaveMapService>::SharedPtr save_client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      pose_publisher_;
  // /initialpose is published asynchronously (10 x 50 ms) so the HTTP handler never sleeps.
  std::mutex pose_mutex_;
  rclcpp::TimerBase::SharedPtr pose_timer_;
  int pose_burst_remaining_ = 0;
  geometry_msgs::msg::PoseWithCovarianceStamped pose_burst_msg_;
};

}  // namespace umeonigiri_webnav
