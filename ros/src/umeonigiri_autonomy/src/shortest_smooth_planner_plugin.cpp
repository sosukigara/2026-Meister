// SPDX-License-Identifier: MIT
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

namespace umeonigiri_autonomy {

class ShortestSmoothPlanner : public nav2_core::GlobalPlanner {
 public:
  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
      std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override {
    tf_ = std::move(tf);
    node_ = parent;
    name_ = std::move(name);
    costmap_ros_ = std::move(costmap_ros);
    auto node = node_.lock();
    if (!node) {
      return;
    }
    clock_ = node->get_clock();
    logger_ = node->get_logger();

    nav2_util::declare_parameter_if_not_declared(node, name_ + ".allow_unknown", rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".cost_weight", rclcpp::ParameterValue(0.35));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".obstacle_cost", rclcpp::ParameterValue(253));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".safety_cost", rclcpp::ParameterValue(180));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".goal_tolerance_m", rclcpp::ParameterValue(0.25));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".sample_spacing_m", rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".min_turning_radius_m", rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".smooth_iterations", rclcpp::ParameterValue(160));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_expansions", rclcpp::ParameterValue(250000));
    // Legacy YAML compatibility (unused by analytical G2 quintic Bezier filleting).
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".smooth_weight", rclcpp::ParameterValue(0.45));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".data_weight", rclcpp::ParameterValue(0.015));

    {
      std::lock_guard<std::mutex> lock(cfg_mutex_);
      int obstacle_cost = 253;
      int safety_cost = 180;
      node->get_parameter(name_ + ".allow_unknown", cfg_.allow_unknown);
      node->get_parameter(name_ + ".cost_weight", cfg_.cost_weight);
      node->get_parameter(name_ + ".obstacle_cost", obstacle_cost);
      cfg_.obstacle_cost = static_cast<uint8_t>(std::clamp(obstacle_cost, 2, 254));
      node->get_parameter(name_ + ".safety_cost", safety_cost);
      cfg_.safety_cost = static_cast<uint8_t>(
          std::clamp<int>(safety_cost, 1, static_cast<int>(cfg_.obstacle_cost) - 1));
      node->get_parameter(name_ + ".goal_tolerance_m", cfg_.goal_tolerance_m);
      node->get_parameter(name_ + ".sample_spacing_m", cfg_.sample_spacing_m);
      node->get_parameter(name_ + ".min_turning_radius_m", cfg_.min_turning_radius_m);
      node->get_parameter(name_ + ".smooth_iterations", cfg_.smooth_iterations);
      node->get_parameter(name_ + ".max_expansions", cfg_.max_expansions);
      node->get_parameter(name_ + ".smooth_weight", cfg_.smooth_weight);
      node->get_parameter(name_ + ".data_weight", cfg_.data_weight);
      cfg_ = SanitizePlannerConfig(cfg_);
    }

    param_cb_handle_ = node->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult res;
          res.successful = true;
          bool updated_cfg = false;
          {
            std::lock_guard<std::mutex> lock(cfg_mutex_);
            for (const auto& p : params) {
              const std::string& pname = p.get_name();
              if (pname == name_ + ".allow_unknown") {
                cfg_.allow_unknown = p.as_bool();
                updated_cfg = true;
              } else if (pname == name_ + ".cost_weight") {
                const double v = p.as_double();
                if (std::isfinite(v)) cfg_.cost_weight = v;
                updated_cfg = true;
              } else if (pname == name_ + ".obstacle_cost") {
                cfg_.obstacle_cost = static_cast<uint8_t>(std::clamp<int64_t>(p.as_int(), 2, 254));
                updated_cfg = true;
              } else if (pname == name_ + ".safety_cost") {
                cfg_.safety_cost = static_cast<uint8_t>(std::clamp<int64_t>(p.as_int(), 1, 252));
                updated_cfg = true;
              } else if (pname == name_ + ".goal_tolerance_m") {
                const double v = p.as_double();
                if (std::isfinite(v)) cfg_.goal_tolerance_m = v;
                updated_cfg = true;
              } else if (pname == name_ + ".sample_spacing_m") {
                const double v = p.as_double();
                if (std::isfinite(v)) cfg_.sample_spacing_m = v;
                updated_cfg = true;
              } else if (pname == name_ + ".min_turning_radius_m") {
                const double v = p.as_double();
                if (std::isfinite(v)) cfg_.min_turning_radius_m = v;
                updated_cfg = true;
              } else if (pname == name_ + ".smooth_iterations") {
                cfg_.smooth_iterations =
                    static_cast<int>(std::clamp<int64_t>(p.as_int(), 0, 10000));
                updated_cfg = true;
              } else if (pname == name_ + ".max_expansions") {
                cfg_.max_expansions =
                    static_cast<int>(std::clamp<int64_t>(p.as_int(), 1000, 10000000));
                updated_cfg = true;
              }
            }
            cfg_ = SanitizePlannerConfig(cfg_);
          }
          if (updated_cfg) {
            std::lock_guard<std::mutex> cache_lock(cached_plans_mutex_);
            cached_plans_.clear();
          }
          return res;
        });
  }

  void cleanup() override {
    if (auto node = node_.lock(); node && param_cb_handle_) {
      node->remove_on_set_parameters_callback(param_cb_handle_.get());
    }
    param_cb_handle_.reset();
    std::lock_guard<std::mutex> lock(cached_plans_mutex_);
    cached_plans_.clear();
  }
  void activate() override {
    std::lock_guard<std::mutex> lock(cached_plans_mutex_);
    cached_plans_.clear();
  }
  void deactivate() override {
    std::lock_guard<std::mutex> lock(cached_plans_mutex_);
    cached_plans_.clear();
  }

  nav_msgs::msg::Path createPlan(
      const geometry_msgs::msg::PoseStamped& start,
      const geometry_msgs::msg::PoseStamped& goal,
      std::function<bool()> cancel_checker) override {
    if (!costmap_ros_ || !clock_) {
      throw nav2_core::PlannerException("ShortestSmoothPlanner is not configured");
    }
    nav_msgs::msg::Path path;
    path.header.stamp = clock_->now();
    path.header.frame_id = costmap_ros_->getGlobalFrameID();

    auto* costmap = costmap_ros_->getCostmap();
    if (!costmap) {
      throw nav2_core::PlannerException("Costmap is null");
    }

    geometry_msgs::msg::PoseStamped start_in_global = start;
    geometry_msgs::msg::PoseStamped goal_in_global = goal;
    auto transform_to_global = [&](geometry_msgs::msg::PoseStamped& ps, const char* label) {
      if (!ps.header.frame_id.empty() && ps.header.frame_id != path.header.frame_id) {
        if (!tf_) {
          throw nav2_core::PlannerException(
              std::string("TF buffer unavailable to transform ") + label + " pose into " +
              path.header.frame_id);
        }
        try {
          geometry_msgs::msg::PoseStamped in = ps;
          in.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
          ps = tf_->transform(in, path.header.frame_id, tf2::durationFromSec(0.2));
        } catch (const tf2::TransformException& ex) {
          throw nav2_core::PlannerException(
              std::string("Failed to transform ") + label + " pose: " + ex.what());
        }
      }
    };
    transform_to_global(start_in_global, "start");
    transform_to_global(goal_in_global, "goal");

    const Point2D start_pt{start_in_global.pose.position.x, start_in_global.pose.position.y};
    const Point2D goal_pt{goal_in_global.pose.position.x, goal_in_global.pose.position.y};
    if (!std::isfinite(start_pt.x) || !std::isfinite(start_pt.y) ||
        !std::isfinite(goal_pt.x) || !std::isfinite(goal_pt.y)) {
      throw nav2_core::PlannerException("Non-finite start or goal pose in ShortestSmoothPlanner");
    }

    // Snapshot cached leg under lock so lifecycle transitions cannot race with createPlan().
    std::vector<Pose2D> prev_poses;
    Point2D prev_goal{};
    {
      std::lock_guard<std::mutex> lock(cached_plans_mutex_);
      for (const auto& entry : cached_plans_) {
        if (std::hypot(entry.goal.x - goal_pt.x, entry.goal.y - goal_pt.y) < 0.05) {
          prev_poses = entry.poses;
          prev_goal = entry.goal;
          break;
        }
      }
    }

    PlannerConfig cfg_snapshot;
    {
      std::lock_guard<std::mutex> lock(cfg_mutex_);
      cfg_snapshot = cfg_;
    }
    const auto footprint_ros = costmap_ros_->getRobotFootprint();
    cfg_snapshot.footprint.clear();
    cfg_snapshot.footprint.reserve(footprint_ros.size());
    for (const auto& pt : footprint_ros) {
      cfg_snapshot.footprint.push_back({pt.x, pt.y});
    }

    // Copy costmap into a thread-local buffer so costmap update threads are not blocked during JPS.
    thread_local std::vector<uint8_t> costmap_snapshot;
    CostGridView view;
    {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
      const unsigned char* raw = costmap->getCharMap();
      const unsigned int sx = costmap->getSizeInCellsX();
      const unsigned int sy = costmap->getSizeInCellsY();
      const std::size_t n = static_cast<std::size_t>(sx) * static_cast<std::size_t>(sy);
      if (!raw || n == 0) {
        throw nav2_core::PlannerException("Costmap char map is empty");
      }
      costmap_snapshot.resize(n);
      std::memcpy(costmap_snapshot.data(), raw, n);
      view.data = costmap_snapshot.data();
      view.width = static_cast<int>(sx);
      view.height = static_cast<int>(sy);
      view.resolution = costmap->getResolution();
      view.origin_x = costmap->getOriginX();
      view.origin_y = costmap->getOriginY();
    }

    PlanResult res = PlanWithPathHysteresis(
        view,
        start_pt,
        goal_pt,
        prev_poses,
        prev_goal,
        cfg_snapshot,
        cancel_checker);

    if (!res.success || res.poses.empty()) {
      std::lock_guard<std::mutex> lock(cached_plans_mutex_);
      for (auto it = cached_plans_.begin(); it != cached_plans_.end(); ++it) {
        if (std::hypot(it->goal.x - goal_pt.x, it->goal.y - goal_pt.y) < 0.05) {
          cached_plans_.erase(it);
          break;
        }
      }
      throw nav2_core::NoValidPathCouldBeFound("ShortestSmoothPlanner failed to find a path");
    }

    {
      std::lock_guard<std::mutex> lock(cached_plans_mutex_);
      const Point2D path_goal{res.poses.back().x, res.poses.back().y};
      bool updated = false;
      for (auto& entry : cached_plans_) {
        if (std::hypot(entry.goal.x - goal_pt.x, entry.goal.y - goal_pt.y) < 0.05) {
          entry.goal = path_goal;
          entry.poses = res.poses;
          updated = true;
          break;
        }
      }
      if (!updated) {
        constexpr std::size_t kMaxCachedGoals = 16;
        if (cached_plans_.size() >= kMaxCachedGoals) {
          cached_plans_.erase(cached_plans_.begin());
        }
        cached_plans_.push_back({path_goal, res.poses});
      }
    }

    path.poses.reserve(res.poses.size());
    for (const auto& p : res.poses) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.z = std::sin(p.yaw * 0.5);
      ps.pose.orientation.w = std::cos(p.yaw * 0.5);
      path.poses.push_back(ps);
    }
    if (!path.poses.empty()) {
      path.poses.back().pose.orientation = goal_in_global.pose.orientation;
    }
    return path;
  }

 private:
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("ShortestSmoothPlanner")};
  std::mutex cfg_mutex_;
  PlannerConfig cfg_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  struct CachedGoalPlan {
    Point2D goal{};
    std::vector<Pose2D> poses;
  };
  std::mutex cached_plans_mutex_;
  std::vector<CachedGoalPlan> cached_plans_;
};

}  // namespace umeonigiri_autonomy

PLUGINLIB_EXPORT_CLASS(umeonigiri_autonomy::ShortestSmoothPlanner, nav2_core::GlobalPlanner)
