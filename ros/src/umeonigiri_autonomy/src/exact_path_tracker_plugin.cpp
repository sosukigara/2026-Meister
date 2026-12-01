// SPDX-License-Identifier: MIT
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"

namespace umeonigiri_autonomy {

class ExactPathTracker : public nav2_core::Controller {
 public:
  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
      std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override {
    node_ = parent;
    name_ = std::move(name);
    tf_ = std::move(tf);
    costmap_ros_ = std::move(costmap_ros);

    auto node = node_.lock();
    if (!node) {
      return;
    }
    clock_ = node->get_clock();
    logger_ = node->get_logger();

    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_linear_vel", rclcpp::ParameterValue(0.50));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".min_linear_vel", rclcpp::ParameterValue(0.08));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_angular_vel", rclcpp::ParameterValue(1.40));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_linear_accel", rclcpp::ParameterValue(0.90));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_linear_decel", rclcpp::ParameterValue(1.10));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_angular_accel", rclcpp::ParameterValue(2.40));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_lateral_accel", rclcpp::ParameterValue(0.45));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".k_y", rclcpp::ParameterValue(8.0));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".k_theta", rclcpp::ParameterValue(3.2));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".curvature_lookahead_m", rclcpp::ParameterValue(0.08));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".start_rotate_enter_rad", rclcpp::ParameterValue(1.15));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".start_rotate_exit_rad", rclcpp::ParameterValue(0.25));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".start_rotate_vel", rclcpp::ParameterValue(1.00));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".goal_xy_tolerance", rclcpp::ParameterValue(0.12));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".transform_tolerance", rclcpp::ParameterValue(0.15));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".collision_check_time_s", rclcpp::ParameterValue(0.60));

    node->get_parameter(name_ + ".max_linear_vel", base_cfg_.max_linear_vel);
    node->get_parameter(name_ + ".min_linear_vel", base_cfg_.min_linear_vel);
    node->get_parameter(name_ + ".max_angular_vel", base_cfg_.max_angular_vel);
    node->get_parameter(name_ + ".max_linear_accel", base_cfg_.max_linear_accel);
    node->get_parameter(name_ + ".max_linear_decel", base_cfg_.max_linear_decel);
    node->get_parameter(name_ + ".max_angular_accel", base_cfg_.max_angular_accel);
    node->get_parameter(name_ + ".max_lateral_accel", base_cfg_.max_lateral_accel);
    node->get_parameter(name_ + ".k_y", base_cfg_.k_y);
    node->get_parameter(name_ + ".k_theta", base_cfg_.k_theta);
    node->get_parameter(name_ + ".curvature_lookahead_m", base_cfg_.curvature_lookahead_m);
    node->get_parameter(name_ + ".start_rotate_enter_rad", base_cfg_.start_rotate_enter_rad);
    node->get_parameter(name_ + ".start_rotate_exit_rad", base_cfg_.start_rotate_exit_rad);
    node->get_parameter(name_ + ".start_rotate_vel", base_cfg_.start_rotate_vel);
    node->get_parameter(name_ + ".goal_xy_tolerance", base_cfg_.goal_xy_tolerance);
    node->get_parameter(name_ + ".transform_tolerance", transform_tolerance_);
    node->get_parameter(name_ + ".collision_check_time_s", collision_check_time_s_);

    active_cfg_ = base_cfg_;
    core_.SetConfig(active_cfg_);
  }

  void cleanup() override { core_.Reset(); }
  void activate() override { last_cmd_time_ = rclcpp::Time(0, 0, clock_->get_clock_type()); }
  void deactivate() override {}

  void setPlan(const nav_msgs::msg::Path& path) override {
    global_frame_ = path.header.frame_id;
    std::vector<Point2D> pts;
    pts.reserve(path.poses.size());
    for (const auto& ps : path.poses) {
      pts.push_back({ps.pose.position.x, ps.pose.position.y});
    }
    core_.SetPath(pts);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker) override {
    (void)velocity;
    (void)goal_checker;

    geometry_msgs::msg::PoseStamped plan_pose = pose;
    if (!global_frame_.empty() && pose.header.frame_id != global_frame_) {
      try {
        geometry_msgs::msg::PoseStamped in = pose;
        in.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
        plan_pose = tf_->transform(in, global_frame_, tf2::durationFromSec(transform_tolerance_));
      } catch (const tf2::TransformException& ex) {
        throw nav2_core::ControllerTFError(std::string("TF error in ExactPathTracker: ") + ex.what());
      }
    }

    const rclcpp::Time now = clock_->now();
    double dt = 0.04;
    if (last_cmd_time_.nanoseconds() > 0) {
      const double raw_dt = (now - last_cmd_time_).seconds();
      if (raw_dt > 0.002 && raw_dt < 0.25) {
        dt = raw_dt;
      }
    }
    last_cmd_time_ = now;

    const Pose2D robot{
        plan_pose.pose.position.x,
        plan_pose.pose.position.y,
        tf2::getYaw(plan_pose.pose.orientation)};

    const TrackerCommand cmd = core_.ComputeVelocity(robot, dt);

    if (cmd.vx > 0.02 && collision_check_time_s_ > 0.0 && IsForwardPathBlocked(pose, cmd.vx, cmd.wz)) {
      throw nav2_core::NoValidControl("ExactPathTracker detected imminent obstacle collision");
    }

    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now;
    out.header.frame_id = pose.header.frame_id;
    out.twist.linear.x = cmd.vx;
    out.twist.angular.z = cmd.wz;
    return out;
  }

  void setSpeedLimit(const double& speed_limit, const bool& percentage) override {
    active_cfg_ = base_cfg_;
    if (speed_limit > 0.0) {
      if (percentage) {
        active_cfg_.max_linear_vel = base_cfg_.max_linear_vel * std::clamp(speed_limit / 100.0, 0.1, 1.0);
      } else {
        active_cfg_.max_linear_vel = std::min(base_cfg_.max_linear_vel, speed_limit);
      }
    }
    core_.SetConfig(active_cfg_);
  }

  void reset() override {
    core_.Reset();
    last_cmd_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
  }

 private:
  bool IsForwardPathBlocked(const geometry_msgs::msg::PoseStamped& local_pose,
                            double vx, double wz) const {
    auto* costmap = costmap_ros_->getCostmap();
    if (!costmap) {
      return false;
    }
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    double x = local_pose.pose.position.x;
    double y = local_pose.pose.position.y;
    double yaw = tf2::getYaw(local_pose.pose.orientation);

    unsigned int mx0 = 0, my0 = 0;
    const bool start_in_collision =
        costmap->worldToMap(x, y, mx0, my0) &&
        costmap->getCost(mx0, my0) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;

    constexpr double kSimDt = 0.05;
    const int steps = std::max(1, static_cast<int>(std::ceil(collision_check_time_s_ / kSimDt)));
    for (int i = 1; i <= steps; ++i) {
      x += vx * std::cos(yaw) * kSimDt;
      y += vx * std::sin(yaw) * kSimDt;
      yaw += wz * kSimDt;
      unsigned int mx = 0, my = 0;
      if (!costmap->worldToMap(x, y, mx, my)) {
        break;
      }
      const unsigned char c = costmap->getCost(mx, my);
      if (c == nav2_costmap_2d::NO_INFORMATION) {
        continue;
      }
      if (c >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        // Allow escaping if robot started slightly inside inflated boundary and is moving away.
        if (start_in_collision && i <= 2) {
          continue;
        }
        return true;
      }
    }
    return false;
  }

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("ExactPathTracker")};
  std::string global_frame_;
  TrackerConfig base_cfg_;
  TrackerConfig active_cfg_;
  ExactPathTrackerCore core_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  double transform_tolerance_{0.15};
  double collision_check_time_s_{0.60};
};

}  // namespace umeonigiri_autonomy

PLUGINLIB_EXPORT_CLASS(umeonigiri_autonomy::ExactPathTracker, nav2_core::Controller)
