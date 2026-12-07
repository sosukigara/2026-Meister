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
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

namespace umeonigiri_autonomy {

class ShortestSmoothPlanner : public nav2_core::GlobalPlanner {
 public:
  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
      std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override {
    (void)tf;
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
      cfg_.cost_weight = std::isfinite(cfg_.cost_weight) ? std::max(0.0, cfg_.cost_weight) : 0.35;
      cfg_.goal_tolerance_m =
          std::isfinite(cfg_.goal_tolerance_m) ? std::clamp(cfg_.goal_tolerance_m, 0.0, 5.0) : 0.25;
      cfg_.sample_spacing_m =
          std::isfinite(cfg_.sample_spacing_m) ? std::clamp(cfg_.sample_spacing_m, 0.005, 1.0) : 0.05;
      cfg_.min_turning_radius_m =
          std::isfinite(cfg_.min_turning_radius_m) ? std::clamp(cfg_.min_turning_radius_m, 0.0, 10.0) : 0.0;
      cfg_.smooth_iterations = std::max(0, cfg_.smooth_iterations);
      cfg_.max_expansions = std::max(1000, cfg_.max_expansions);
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
                cfg_.cost_weight = std::isfinite(v) ? std::max(0.0, v) : cfg_.cost_weight;
                updated_cfg = true;
              } else if (pname == name_ + ".obstacle_cost") {
                cfg_.obstacle_cost = static_cast<uint8_t>(std::clamp<int64_t>(p.as_int(), 2, 254));
                updated_cfg = true;
              } else if (pname == name_ + ".safety_cost") {
                cfg_.safety_cost = static_cast<uint8_t>(std::clamp<int64_t>(p.as_int(), 1, 252));
                updated_cfg = true;
              } else if (pname == name_ + ".goal_tolerance_m") {
                const double v = p.as_double();
                cfg_.goal_tolerance_m = std::isfinite(v) ? std::max(0.0, v) : cfg_.goal_tolerance_m;
                updated_cfg = true;
              } else if (pname == name_ + ".sample_spacing_m") {
                const double v = p.as_double();
                cfg_.sample_spacing_m = std::isfinite(v) ? std::max(0.005, v) : cfg_.sample_spacing_m;
                updated_cfg = true;
              } else if (pname == name_ + ".min_turning_radius_m") {
                const double v = p.as_double();
                cfg_.min_turning_radius_m = std::isfinite(v) ? std::max(0.0, v) : cfg_.min_turning_radius_m;
                updated_cfg = true;
              } else if (pname == name_ + ".smooth_iterations") {
                cfg_.smooth_iterations = static_cast<int>(std::max<int64_t>(0, p.as_int()));
                updated_cfg = true;
              } else if (pname == name_ + ".max_expansions") {
                cfg_.max_expansions = static_cast<int>(std::max<int64_t>(1000, p.as_int()));
                updated_cfg = true;
              }
            }
            cfg_.safety_cost = std::min<uint8_t>(
                cfg_.safety_cost, static_cast<uint8_t>(std::max<int>(1, static_cast<int>(cfg_.obstacle_cost) - 1)));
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

    const Point2D start_pt{start.pose.position.x, start.pose.position.y};
    const Point2D goal_pt{goal.pose.position.x, goal.pose.position.y};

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
      bool updated = false;
      for (auto& entry : cached_plans_) {
        if (std::hypot(entry.goal.x - goal_pt.x, entry.goal.y - goal_pt.y) < 0.05) {
          entry.goal = goal_pt;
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
        cached_plans_.push_back({goal_pt, res.poses});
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
      path.poses.back().pose.orientation = goal.pose.orientation;
    }
    return path;
  }

 private:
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
