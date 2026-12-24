// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_MAP_LISTENER_HPP_
#define UMEONIGIRI_WEBNAV_MAP_LISTENER_HPP_

#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "umeonigiri_webnav/map_cache.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

struct PlanarTransform {
  double tx = 0.0;
  double ty = 0.0;
  double yaw = 0.0;
};

struct PlanarVelocity {
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

struct OdomPose {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  std::chrono::steady_clock::time_point stamp{};
};

// Assumes planar motion (roll = pitch = 0).
double YawOf(const geometry_msgs::msg::Quaternion& q);

PlanarTransform ComposePose(const PlanarTransform& map_odom,
                            const PlanarTransform& odom_base);

class MapListener : public MapSource {
 public:
  explicit MapListener(rclcpp::Node::SharedPtr shared_node = nullptr);

  std::optional<nlohmann::json> Metadata() override;
  std::optional<MapImage> RenderPng() override;
  std::optional<nlohmann::json> RobotPose() override;
  std::vector<Waypoint> CoverageWaypoints(double spacing_m, double clearance_m) override;
  std::optional<OdomPose> LatestOdomPose(std::chrono::milliseconds max_age) const;

 private:
  void OnTf(const tf2_msgs::msg::TFMessage& msg);
  void OnOdom(const nav_msgs::msg::Odometry& msg);

  rclcpp::Node::SharedPtr node_;
  mutable std::mutex lock_;
  std::optional<PlanarTransform> map_odom_;
  std::optional<PlanarTransform> odom_base_;
  std::optional<PlanarVelocity> velocity_;
  std::optional<OdomPose> odom_pose_;
  MapCache cache_;
  // Keep subscription handles alive; dropping them unsubscribes in Jazzy.
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_MAP_LISTENER_HPP_
