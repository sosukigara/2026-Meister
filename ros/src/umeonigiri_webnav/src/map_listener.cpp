// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/map_listener.hpp"
#include "umeonigiri_webnav/coverage_planner.hpp"

#include <cmath>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace umeonigiri_webnav {
namespace {

// TRANSIENT_LOCAL matches slam_toolbox so late-joining servers get the initial map.
rclcpp::QoS MapQos() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

// TRANSIENT_LOCAL receives latched static transforms.
rclcpp::QoS StaticTfQos() {
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();
}

std::string NormalizeFrameId(const std::string& f) {
  if (!f.empty() && f.front() == '/') {
    return f.substr(1);
  }
  return f;
}

}  // namespace

double YawOf(const geometry_msgs::msg::Quaternion& q) {
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

PlanarTransform ComposePose(const PlanarTransform& map_odom,
                            const PlanarTransform& odom_base) {
  return PlanarTransform{
      map_odom.tx + std::cos(map_odom.yaw) * odom_base.tx -
          std::sin(map_odom.yaw) * odom_base.ty,
      map_odom.ty + std::sin(map_odom.yaw) * odom_base.tx +
          std::cos(map_odom.yaw) * odom_base.ty,
      map_odom.yaw + odom_base.yaw};
}

MapListener::MapListener(rclcpp::Node::SharedPtr shared_node)
    : node_(shared_node ? std::move(shared_node)
                        : std::make_shared<rclcpp::Node>("umeonigiri_webnav_map_listener")) {
  // rclcpp rejects intra-process comms on TRANSIENT_LOCAL subscriptions; disable it
  // explicitly on /map and /tf_static so MapListener works inside intra-process containers.
  rclcpp::SubscriptionOptions transient_opts;
  transient_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", MapQos(), [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        cache_.SetGrid(std::move(msg));
      },
      transient_opts);
  tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(50),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { OnTf(*msg); });
  tf_static_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", StaticTfQos(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { OnTf(*msg); },
      transient_opts);
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(20),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { OnOdom(*msg); });
}

void MapListener::OnOdom(const nav_msgs::msg::Odometry& msg) {
  const double vx = msg.twist.twist.linear.x;
  const double vy = msg.twist.twist.linear.y;
  const double wz = msg.twist.twist.angular.z;
  const bool vel_valid = std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);

  const double x = msg.pose.pose.position.x;
  const double y = msg.pose.pose.position.y;
  const double yaw = YawOf(msg.pose.pose.orientation);
  const bool pose_valid = std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw);

  if (!vel_valid && !pose_valid) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(lock_);
  if (vel_valid) {
    velocity_ = PlanarVelocity{vx, vy, wz};
  }
  if (pose_valid) {
    odom_pose_ = OdomPose{x, y, yaw, now};
  }
}

std::optional<OdomPose> MapListener::LatestOdomPose(std::chrono::milliseconds max_age) const {
  std::lock_guard<std::mutex> lock(lock_);
  if (!odom_pose_) {
    return std::nullopt;
  }
  if (std::chrono::steady_clock::now() - odom_pose_->stamp > max_age) {
    return std::nullopt;
  }
  return odom_pose_;
}

void MapListener::OnTf(const tf2_msgs::msg::TFMessage& msg) {
  // /tf arrives at 20-50 Hz; scan once and update under a single lock.
  bool found_map_odom = false;
  bool found_odom_base = false;
  PlanarTransform map_odom;
  PlanarTransform odom_base;
  for (const auto& t : msg.transforms) {
    const std::string parent = NormalizeFrameId(t.header.frame_id);
    const std::string child = NormalizeFrameId(t.child_frame_id);
    const double tx = t.transform.translation.x;
    const double ty = t.transform.translation.y;
    const double yaw = YawOf(t.transform.rotation);
    if (!std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(yaw)) {
      continue;
    }
    if (parent == "map" && child == "odom") {
      map_odom = PlanarTransform{tx, ty, yaw};
      found_map_odom = true;
    } else if (parent == "odom" &&
               (child == "base_footprint" || child == "base_link")) {
      odom_base = PlanarTransform{tx, ty, yaw};
      found_odom_base = true;
    }
  }
  if (!found_map_odom && !found_odom_base) {
    return;
  }
  std::lock_guard<std::mutex> lock(lock_);
  if (found_map_odom) {
    map_odom_ = map_odom;
  }
  if (found_odom_base) {
    odom_base_ = odom_base;
  }
}

std::optional<nlohmann::json> MapListener::RobotPose() {
  std::optional<PlanarTransform> map_odom;
  std::optional<PlanarTransform> odom_base;
  std::optional<PlanarVelocity> velocity;
  {
    std::lock_guard<std::mutex> lock(lock_);
    map_odom = map_odom_;
    odom_base = odom_base_;
    velocity = velocity_;
  }
  if (!map_odom || !odom_base) {
    return std::nullopt;
  }
  const PlanarTransform pose = ComposePose(*map_odom, *odom_base);
  nlohmann::json out{{"x", pose.tx}, {"y", pose.ty}, {"yaw", pose.yaw},
                     {"has_velocity", velocity.has_value()}};
  if (velocity) {
    out["vx"] = velocity->vx;
    out["vy"] = velocity->vy;
    out["wz"] = velocity->wz;
    out["speed"] = std::hypot(velocity->vx, velocity->vy);
  }
  return out;
}

std::optional<nlohmann::json> MapListener::Metadata() {
  const MapSnapshot snapshot = cache_.Snapshot();
  // Treat 0x0 grids (emitted briefly on empty worlds) as no map to avoid NaN transforms.
  if (!snapshot.grid || snapshot.grid->info.width == 0 ||
      snapshot.grid->info.height == 0) {
    return std::nullopt;
  }
  return MetadataOf(*snapshot.grid, snapshot.bounds);
}

std::optional<MapImage> MapListener::RenderPng() { return cache_.RenderPng(); }

std::vector<Waypoint> MapListener::CoverageWaypoints(double spacing_m, double clearance_m) {
  const MapSnapshot snapshot = cache_.Snapshot();
  if (!snapshot.grid || snapshot.grid->info.width == 0 ||
      snapshot.grid->info.height == 0) {
    return {};
  }
  std::optional<std::pair<double, double>> start_xy;
  if (const auto pose = RobotPose(); pose && pose->contains("x") && pose->contains("y")) {
    start_xy = std::make_pair((*pose)["x"].get<double>(), (*pose)["y"].get<double>());
  }
  return PlanFloorCoverage(*snapshot.grid, spacing_m, clearance_m, start_xy);
}

}  // namespace umeonigiri_webnav
