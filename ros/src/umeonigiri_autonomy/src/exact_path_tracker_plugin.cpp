// SPDX-License-Identifier: MIT
#include <algorithm>
#include <cmath>
#include <cstdio>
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
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "umeonigiri_autonomy/forward_clearance_checker.hpp"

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

    nav2_util::declare_parameter_if_not_declared(node, name_ + ".wheelbase_m", rclcpp::ParameterValue(0.6075));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_linear_vel", rclcpp::ParameterValue(0.50));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".min_linear_vel", rclcpp::ParameterValue(0.08));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_angular_vel", rclcpp::ParameterValue(1.40));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_linear_accel", rclcpp::ParameterValue(0.90));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_linear_decel", rclcpp::ParameterValue(1.10));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_angular_accel", rclcpp::ParameterValue(2.40));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_lateral_accel", rclcpp::ParameterValue(0.45));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".k_y", rclcpp::ParameterValue(12.0));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".k_theta", rclcpp::ParameterValue(4.2));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".k_i_lat", rclcpp::ParameterValue(0.55));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_lat_integral_rad", rclcpp::ParameterValue(0.18));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".damping_ratio", rclcpp::ParameterValue(1.00));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".actuator_lag_s", rclcpp::ParameterValue(0.08));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".curvature_lookahead_m", rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_steer_rate_rad_s", rclcpp::ParameterValue(2.2));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".steer_align_tolerance_rad", rclcpp::ParameterValue(0.10));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".steer_align_timeout_s", rclcpp::ParameterValue(0.6));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".steer_time_constant_s", rclcpp::ParameterValue(0.04));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".enable_bidirectional_terminal", rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".terminal_max_reverse_m", rclcpp::ParameterValue(0.15));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".min_turning_radius_m", rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(
        node, name_ + ".allow_in_place_rotation_with_min_radius", rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".start_rotate_enter_rad", rclcpp::ParameterValue(1.15));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".start_rotate_exit_rad", rclcpp::ParameterValue(0.10));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".start_rotate_vel", rclcpp::ParameterValue(1.00));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".goal_xy_tolerance", rclcpp::ParameterValue(0.12));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".goal_yaw_tolerance", rclcpp::ParameterValue(3.15));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".transform_tolerance", rclcpp::ParameterValue(0.15));
    nav2_util::declare_parameter_if_not_declared(node, name_ + ".collision_check_time_s", rclcpp::ParameterValue(0.55));

    node->get_parameter(name_ + ".wheelbase_m", base_cfg_.wheelbase_m);
    node->get_parameter(name_ + ".max_linear_vel", base_cfg_.max_linear_vel);
    node->get_parameter(name_ + ".min_linear_vel", base_cfg_.min_linear_vel);
    node->get_parameter(name_ + ".max_angular_vel", base_cfg_.max_angular_vel);
    node->get_parameter(name_ + ".max_linear_accel", base_cfg_.max_linear_accel);
    node->get_parameter(name_ + ".max_linear_decel", base_cfg_.max_linear_decel);
    node->get_parameter(name_ + ".max_angular_accel", base_cfg_.max_angular_accel);
    node->get_parameter(name_ + ".max_lateral_accel", base_cfg_.max_lateral_accel);
    node->get_parameter(name_ + ".k_y", base_cfg_.k_y);
    node->get_parameter(name_ + ".k_theta", base_cfg_.k_theta);
    node->get_parameter(name_ + ".k_i_lat", base_cfg_.k_i_lat);
    node->get_parameter(name_ + ".max_lat_integral_rad", base_cfg_.max_lat_integral_rad);
    node->get_parameter(name_ + ".damping_ratio", base_cfg_.damping_ratio);
    node->get_parameter(name_ + ".actuator_lag_s", base_cfg_.actuator_lag_s);
    node->get_parameter(name_ + ".curvature_lookahead_m", base_cfg_.curvature_lookahead_m);
    node->get_parameter(name_ + ".max_steer_rate_rad_s", base_cfg_.max_steer_rate_rad_s);
    node->get_parameter(name_ + ".steer_align_tolerance_rad", base_cfg_.steer_align_tolerance_rad);
    node->get_parameter(name_ + ".steer_align_timeout_s", base_cfg_.steer_align_timeout_s);
    node->get_parameter(name_ + ".steer_time_constant_s", base_cfg_.steer_time_constant_s);
    node->get_parameter(name_ + ".enable_bidirectional_terminal", base_cfg_.enable_bidirectional_terminal);
    node->get_parameter(name_ + ".terminal_max_reverse_m", base_cfg_.terminal_max_reverse_m);
    node->get_parameter(name_ + ".min_turning_radius_m", base_cfg_.min_turning_radius_m);
    node->get_parameter(
        name_ + ".allow_in_place_rotation_with_min_radius",
        base_cfg_.allow_in_place_rotation_with_min_radius);
    node->get_parameter(name_ + ".start_rotate_enter_rad", base_cfg_.start_rotate_enter_rad);
    node->get_parameter(name_ + ".start_rotate_exit_rad", base_cfg_.start_rotate_exit_rad);
    node->get_parameter(name_ + ".start_rotate_vel", base_cfg_.start_rotate_vel);
    node->get_parameter(name_ + ".goal_xy_tolerance", base_cfg_.goal_xy_tolerance);
    node->get_parameter(name_ + ".goal_yaw_tolerance", base_cfg_.goal_yaw_tolerance);
    node->get_parameter(name_ + ".transform_tolerance", transform_tolerance_);
    node->get_parameter(name_ + ".collision_check_time_s", collision_check_time_s_);
    transform_tolerance_ =
        std::isfinite(transform_tolerance_) ? std::max(0.0, transform_tolerance_) : 0.15;
    collision_check_time_s_ =
        std::isfinite(collision_check_time_s_) ? std::clamp(collision_check_time_s_, 0.0, 5.0) : 0.55;
    inflation_radius_ = 0.0;
    cost_scaling_factor_ = 0.0;
    clearance_checker_.Configure(0.025, inflation_radius_, cost_scaling_factor_);

    core_.SetConfig(base_cfg_);
    base_cfg_ = core_.Config();
    active_cfg_ = base_cfg_;

    telemetry_pub_ = node->create_publisher<std_msgs::msg::String>(
        "/exact_path_tracker/telemetry", rclcpp::QoS(10).best_effort());
    steer_fb_sub_ = node->create_subscription<std_msgs::msg::Int16MultiArray>(
        "/esp32/steer_angles", 10,
        [this](const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
          if (msg->data.size() < 4) return;
          for (std::size_t i = 0; i < 4; ++i) {
            if (msg->data[i] < -9000) return;
          }
          constexpr double kTenthsDegToRad = M_PI / 1800.0;
          const double fl = msg->data[0] * kTenthsDegToRad;
          const double fr = msg->data[1] * kTenthsDegToRad;
          const double rl = msg->data[2] * kTenthsDegToRad;
          const double rr = msg->data[3] * kTenthsDegToRad;
          std::lock_guard<std::mutex> slock(steer_mutex_);
          latest_steer_avg_rad_ = 0.25 * (fl + fr - rl - rr);
          latest_steer_time_ = clock_ ? clock_->now() : rclcpp::Time(0, 0, RCL_ROS_TIME);
          has_steer_feedback_ = true;
        });

    param_cb_handle_ = node->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult res;
          res.successful = true;
          std::lock_guard<std::mutex> lock(state_mutex_);
          bool updated = false;
          auto apply_finite = [&](const rclcpp::Parameter& p, double& dst) {
            const double v = p.as_double();
            if (std::isfinite(v)) {
              dst = v;
              updated = true;
            }
          };
          for (const auto& p : params) {
            const std::string& pname = p.get_name();
            if (pname == name_ + ".wheelbase_m") apply_finite(p, base_cfg_.wheelbase_m);
            else if (pname == name_ + ".max_linear_vel") apply_finite(p, base_cfg_.max_linear_vel);
            else if (pname == name_ + ".min_linear_vel") apply_finite(p, base_cfg_.min_linear_vel);
            else if (pname == name_ + ".max_angular_vel") apply_finite(p, base_cfg_.max_angular_vel);
            else if (pname == name_ + ".max_linear_accel") apply_finite(p, base_cfg_.max_linear_accel);
            else if (pname == name_ + ".max_linear_decel") apply_finite(p, base_cfg_.max_linear_decel);
            else if (pname == name_ + ".max_angular_accel") apply_finite(p, base_cfg_.max_angular_accel);
            else if (pname == name_ + ".max_lateral_accel") apply_finite(p, base_cfg_.max_lateral_accel);
            else if (pname == name_ + ".k_y") apply_finite(p, base_cfg_.k_y);
            else if (pname == name_ + ".k_theta") apply_finite(p, base_cfg_.k_theta);
            else if (pname == name_ + ".k_i_lat") apply_finite(p, base_cfg_.k_i_lat);
            else if (pname == name_ + ".max_lat_integral_rad") apply_finite(p, base_cfg_.max_lat_integral_rad);
            else if (pname == name_ + ".damping_ratio") apply_finite(p, base_cfg_.damping_ratio);
            else if (pname == name_ + ".actuator_lag_s") apply_finite(p, base_cfg_.actuator_lag_s);
            else if (pname == name_ + ".curvature_lookahead_m") apply_finite(p, base_cfg_.curvature_lookahead_m);
            else if (pname == name_ + ".max_steer_rate_rad_s") apply_finite(p, base_cfg_.max_steer_rate_rad_s);
            else if (pname == name_ + ".steer_align_tolerance_rad") apply_finite(p, base_cfg_.steer_align_tolerance_rad);
            else if (pname == name_ + ".steer_align_timeout_s") apply_finite(p, base_cfg_.steer_align_timeout_s);
            else if (pname == name_ + ".steer_time_constant_s") apply_finite(p, base_cfg_.steer_time_constant_s);
            else if (pname == name_ + ".enable_bidirectional_terminal") {
              base_cfg_.enable_bidirectional_terminal = p.as_bool();
              updated = true;
            } else if (pname == name_ + ".terminal_max_reverse_m") apply_finite(p, base_cfg_.terminal_max_reverse_m);
            else if (pname == name_ + ".min_turning_radius_m") apply_finite(p, base_cfg_.min_turning_radius_m);
            else if (pname == name_ + ".allow_in_place_rotation_with_min_radius") {
              base_cfg_.allow_in_place_rotation_with_min_radius = p.as_bool();
              updated = true;
            } else if (pname == name_ + ".start_rotate_enter_rad") apply_finite(p, base_cfg_.start_rotate_enter_rad);
            else if (pname == name_ + ".start_rotate_exit_rad") apply_finite(p, base_cfg_.start_rotate_exit_rad);
            else if (pname == name_ + ".start_rotate_vel") apply_finite(p, base_cfg_.start_rotate_vel);
            else if (pname == name_ + ".goal_xy_tolerance") apply_finite(p, base_cfg_.goal_xy_tolerance);
            else if (pname == name_ + ".goal_yaw_tolerance") apply_finite(p, base_cfg_.goal_yaw_tolerance);
            else if (pname == name_ + ".transform_tolerance") {
              const double v = p.as_double();
              if (std::isfinite(v)) transform_tolerance_ = std::max(0.0, v);
            } else if (pname == name_ + ".collision_check_time_s") {
              const double v = p.as_double();
              if (std::isfinite(v)) collision_check_time_s_ = std::clamp(v, 0.0, 5.0);
            }
          }
          if (updated) {
            core_.SetConfig(base_cfg_);
            base_cfg_ = core_.Config();
            ApplySpeedLimitLocked();
          }
          return res;
        });
  }

  void cleanup() override {
    if (auto node = node_.lock(); node && param_cb_handle_) {
      node->remove_on_set_parameters_callback(param_cb_handle_.get());
    }
    param_cb_handle_.reset();
    std::lock_guard<std::mutex> lock(state_mutex_);
    telemetry_pub_.reset();
    steer_fb_sub_.reset();
    core_.Reset();
  }
  void activate() override {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (telemetry_pub_) {
      telemetry_pub_->on_activate();
    }
    if (clock_) {
      last_cmd_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
      last_telemetry_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
    }
    last_rot_start_ = false;
    last_rot_goal_ = false;
  }
  void deactivate() override {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (telemetry_pub_) {
      telemetry_pub_->on_deactivate();
    }
    clearance_speed_scale_ = 1.0;
    lateral_bias_m_ = 0.0;
    core_.Reset();
    if (clock_) {
      last_cmd_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
      last_telemetry_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
    }
  }

  void setPlan(const nav_msgs::msg::Path& path) override {
    const double goal_yaw = path.poses.empty()
        ? std::numeric_limits<double>::quiet_NaN()
        : tf2::getYaw(path.poses.back().pose.orientation);
    std::lock_guard<std::mutex> lock(state_mutex_);
    plan_pts_scratch_.clear();
    plan_pts_scratch_.reserve(path.poses.size());
    for (const auto& ps : path.poses) {
      plan_pts_scratch_.push_back({ps.pose.position.x, ps.pose.position.y});
    }
    global_frame_ = path.header.frame_id;
    has_goal_pose_ = !path.poses.empty();
    if (has_goal_pose_) {
      goal_pose_ = path.poses.back();
      if (goal_pose_.header.frame_id.empty()) {
        goal_pose_.header.frame_id = global_frame_;
      }
    }
    core_.SetPath(plan_pts_scratch_, goal_yaw);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker) override {
    if (!clock_ || !costmap_ros_) {
      throw nav2_core::ControllerException("ExactPathTracker is not configured");
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    geometry_msgs::msg::PoseStamped plan_pose = pose;
    if (!global_frame_.empty() && pose.header.frame_id != global_frame_) {
      if (!tf_) {
        core_.OnControlAborted();
        throw nav2_core::ControllerTFError("TF buffer is null in ExactPathTracker");
      }
      try {
        geometry_msgs::msg::PoseStamped in = pose;
        in.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
        plan_pose = tf_->transform(in, global_frame_, tf2::durationFromSec(transform_tolerance_));
      } catch (const tf2::TransformException& ex) {
        core_.OnControlAborted();
        throw nav2_core::ControllerTFError(std::string("TF error in ExactPathTracker: ") + ex.what());
      }
    }

    const Pose2D robot{
        plan_pose.pose.position.x,
        plan_pose.pose.position.y,
        tf2::getYaw(plan_pose.pose.orientation)};
    if (!std::isfinite(robot.x) || !std::isfinite(robot.y) || !std::isfinite(robot.yaw)) {
      core_.OnControlAborted();
      throw nav2_core::ControllerException("Non-finite robot pose in ExactPathTracker");
    }

    const rclcpp::Time now = clock_->now();
    double dt = 0.02;  // 50 Hz controller_frequency default on first tick
    if (last_cmd_time_.nanoseconds() > 0) {
      const double raw_dt = (now - last_cmd_time_).seconds();
      if (raw_dt > 0.002 && raw_dt < 0.25) {
        dt = raw_dt;
      }
    }
    last_cmd_time_ = now;

    double steer_meas = std::numeric_limits<double>::quiet_NaN();
    {
      std::lock_guard<std::mutex> slock(steer_mutex_);
      if (has_steer_feedback_ && (now - latest_steer_time_).seconds() <= 0.25) {
        steer_meas = latest_steer_avg_rad_;
      }
    }
    core_.SetSteerAngleMeasurementRad(steer_meas);
    TrackerCommand cmd = core_.ComputeVelocity(
        robot, dt, velocity.linear.x, velocity.angular.z);
    bool goal_checker_nudged = false;

    // Prevent deadlock when core_ declares goal_reached but Nav2's GoalChecker disagrees
    // (e.g. minor odom/map TF skew or tighter external GoalChecker tolerances).
    if (cmd.goal_reached && goal_checker != nullptr && has_goal_pose_) {
      geometry_msgs::msg::PoseStamped goal_in_pose_frame = goal_pose_;
      bool tf_ok = true;
      if (!pose.header.frame_id.empty() && !goal_in_pose_frame.header.frame_id.empty() &&
          goal_in_pose_frame.header.frame_id != pose.header.frame_id) {
        if (tf_) {
          try {
            goal_in_pose_frame.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
            goal_in_pose_frame = tf_->transform(
                goal_in_pose_frame, pose.header.frame_id,
                tf2::durationFromSec(transform_tolerance_));
          } catch (const tf2::TransformException&) {
            tf_ok = false;
          }
        } else {
          tf_ok = false;
        }
      }
      if (tf_ok && !goal_checker->isGoalReached(pose.pose, goal_in_pose_frame.pose, velocity)) {
        const double gdx = goal_in_pose_frame.pose.position.x - pose.pose.position.x;
        const double gdy = goal_in_pose_frame.pose.position.y - pose.pose.position.y;
        const double gdist = std::hypot(gdx, gdy);
        const double cur_yaw = tf2::getYaw(pose.pose.orientation);
        const double goal_yaw = tf2::getYaw(goal_in_pose_frame.pose.orientation);
        if (std::isfinite(cur_yaw) && std::isfinite(goal_yaw)) {
          const double dyaw = std::remainder(goal_yaw - cur_yaw, 2.0 * M_PI);
          const bool can_pivot =
              (active_cfg_.min_turning_radius_m <= 1e-3) ||
              active_cfg_.allow_in_place_rotation_with_min_radius;
          if (gdist > 0.5 * active_cfg_.goal_xy_tolerance) {
            const double bearing = std::atan2(gdy, gdx);
            const double e_b = std::remainder(bearing - cur_yaw, 2.0 * M_PI);
            if (can_pivot && std::abs(e_b) > 0.25) {
              cmd.vx = 0.0;
              const double max_rot = active_cfg_.start_rotate_vel;
              cmd.wz = std::copysign(
                  std::clamp(2.5 * std::abs(e_b), std::min(0.08, max_rot), max_rot), e_b);
            } else {
              const double v_nudge = std::min(active_cfg_.max_linear_vel,
                                              std::max(0.015, 0.5 * gdist));
              cmd.vx = v_nudge;
              cmd.wz = std::clamp(active_cfg_.k_theta * e_b,
                                  -active_cfg_.max_angular_vel, active_cfg_.max_angular_vel);
              if (active_cfg_.min_turning_radius_m > 1e-3) {
                const double max_w = cmd.vx / active_cfg_.min_turning_radius_m;
                cmd.wz = std::clamp(cmd.wz, -max_w, max_w);
              }
            }
          } else if (can_pivot && std::abs(dyaw) > 1e-3) {
            cmd.vx = 0.0;
            const double max_rot = active_cfg_.start_rotate_vel;
            cmd.wz = std::copysign(
                std::clamp(2.5 * std::abs(dyaw), std::min(0.06, max_rot), max_rot), dyaw);
          }
          cmd.goal_reached = false;
          goal_checker_nudged = true;
          core_.OverrideLastCommand(cmd.vx, cmd.wz);
        }
      }
    }

    if ((std::abs(cmd.vx) > 0.005 || std::abs(cmd.wz) > 0.005) && collision_check_time_s_ > 0.0) {
      const ForwardClearance clearance =
          EvaluateForwardClearance(pose, cmd.vx, cmd.wz, cmd.remaining_dist_m);
      if (clearance.blocked) {
        clearance_speed_scale_ = 1.0;
        PublishTelemetry(now, robot, cmd, velocity, dt, goal_checker_nudged, /*blocked=*/true);
        core_.OnControlAborted();
        throw nav2_core::NoValidControl("ExactPathTracker detected imminent obstacle collision");
      }
      // Rate-limit clearance slowdown so downstream velocity_smoother does not distort curvature.
      const double max_step_down = 2.5 * dt;
      const double max_step_up = 1.5 * dt;
      clearance_speed_scale_ = std::clamp(
          clearance.speed_scale,
          clearance_speed_scale_ - max_step_down,
          clearance_speed_scale_ + max_step_up);
      if (clearance_speed_scale_ < 0.999) {
        // Scale vx and wz together to preserve path curvature while yielding to high-cost cells.
        cmd.vx *= clearance_speed_scale_;
        cmd.wz *= clearance_speed_scale_;
        // Avoid boosting vx back up when yielding to nearby obstacles; clamp to clean stop below pivot deadband.
        if (!cmd.rotating_to_start && !cmd.rotating_to_goal &&
            std::abs(cmd.vx) > 1e-6 && std::abs(cmd.vx) < 0.015) {
          cmd.vx = 0.0;
          cmd.wz = 0.0;
        }
        core_.OverrideLastCommand(cmd.vx, cmd.wz);
      }
      if (clearance.max_cost >= 220 && clearance.max_cost < 253) {
        lateral_bias_m_ += (clearance.lateral_bias_m - lateral_bias_m_) *
                           std::min(1.0, 4.0 * dt);
        const double lookahead = 0.30;
        cmd.wz = std::clamp(cmd.wz + cmd.vx * lateral_bias_m_ / (lookahead * lookahead),
                            -active_cfg_.max_angular_vel, active_cfg_.max_angular_vel);
      } else {
        lateral_bias_m_ *= std::exp(-2.0 * dt);
      }
    } else {
      clearance_speed_scale_ = std::min(1.0, clearance_speed_scale_ + 1.5 * dt);
      lateral_bias_m_ *= std::exp(-2.0 * dt);
    }

    PublishTelemetry(now, robot, cmd, velocity, dt, goal_checker_nudged, /*blocked=*/false);

    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now;
    out.header.frame_id = pose.header.frame_id;
    out.twist.linear.x = cmd.vx;
    out.twist.angular.z = cmd.wz;
    return out;
  }

  void setSpeedLimit(const double& speed_limit, const bool& percentage) override {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (std::isfinite(speed_limit) && speed_limit > 0.0) {
      has_speed_limit_ = true;
      speed_limit_value_ = speed_limit;
      speed_limit_percentage_ = percentage;
    } else {
      has_speed_limit_ = false;
    }
    ApplySpeedLimitLocked();
  }

  void reset() override {
    std::lock_guard<std::mutex> lock(state_mutex_);
    clearance_speed_scale_ = 1.0;
    lateral_bias_m_ = 0.0;
    core_.Reset();
    if (clock_) {
      last_cmd_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
    }
  }

 private:
  struct ForwardClearance {
    bool blocked{false};
    double speed_scale{1.0};
    unsigned char max_cost{0};
    double lateral_bias_m{0.0};
  };

  ForwardClearance EvaluateForwardClearance(const geometry_msgs::msg::PoseStamped& local_pose,
                                            double vx, double wz, double remaining_dist_m) const {
    ForwardClearance res;
    auto* costmap = costmap_ros_->getCostmap();
    if (!costmap) {
      return res;
    }
    geometry_msgs::msg::PoseStamped costmap_pose = local_pose;
    const std::string costmap_frame = costmap_ros_->getGlobalFrameID();
    if (!costmap_frame.empty() && !local_pose.header.frame_id.empty() &&
        local_pose.header.frame_id != costmap_frame) {
      if (!tf_) {
        res.blocked = true;
        res.speed_scale = 0.0;
        return res;
      }
      try {
        geometry_msgs::msg::PoseStamped in = local_pose;
        in.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
        costmap_pose = tf_->transform(in, costmap_frame, tf2::durationFromSec(transform_tolerance_));
      } catch (const tf2::TransformException&) {
        res.blocked = true;
        res.speed_scale = 0.0;
        return res;
      }
    }
    // Clamp forward collision horizon to remaining distance so walls past the goal do not
    // false-trigger; for in-place rotations, simulate rotation sweep directly.
    const bool pure_rotation = (std::abs(vx) <= 0.02);
    double check_time = collision_check_time_s_;
    if (pure_rotation) {
      check_time = std::min(collision_check_time_s_, 0.50);
    } else {
      const double max_check_dist = std::max(0.05, remaining_dist_m - 0.04);
      check_time = std::min(collision_check_time_s_, max_check_dist / std::max(std::abs(vx), 0.05));
    }
    if (vx < -0.005) {
      // Bidirectional terminal micro-reverse requires an explicit 0.20 m rear clearance sweep.
      const double reverse_time = 0.20 / std::max(std::abs(vx), 0.05);
      check_time = std::max(check_time, std::min(reverse_time, 20.0));
    }
    if (check_time <= 0.02) {
      return res;
    }

    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    const unsigned char* char_map = costmap->getCharMap();
    const int size_x = static_cast<int>(costmap->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap->getSizeInCellsY());
    const double resolution = costmap->getResolution();
    if (!char_map || size_x <= 0 || size_y <= 0 ||
        !std::isfinite(resolution) || resolution <= 1e-9) {
      return res;
    }
    const double origin_x = costmap->getOriginX();
    const double origin_y = costmap->getOriginY();
    const double x = costmap_pose.pose.position.x;
    const double y = costmap_pose.pose.position.y;
    const double yaw = tf2::getYaw(costmap_pose.pose.orientation);
    if (!std::isfinite(origin_x) || !std::isfinite(origin_y) ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
      res.blocked = true;
      res.speed_scale = 0.0;
      return res;
    }

    const auto footprint_ros = costmap_ros_->getRobotFootprint();
    footprint_scratch_.clear();
    footprint_scratch_.reserve(footprint_ros.size());
    for (const auto& pt : footprint_ros) {
      footprint_scratch_.push_back({pt.x, pt.y});
    }
    double found_inflation_radius = 0.0;
    double found_cost_scaling = 0.0;
    bool has_inflation_layer = false;
    if (auto* layered = costmap_ros_->getLayeredCostmap()) {
      if (auto* plugins = layered->getPlugins()) {
        for (const auto& layer : *plugins) {
          if (auto* inflation =
                  dynamic_cast<nav2_costmap_2d::InflationLayer*>(layer.get())) {
            found_inflation_radius = inflation->getInflationRadius();
            found_cost_scaling = inflation->getCostScalingFactor();
            has_inflation_layer = true;
            break;
          }
        }
      }
    }
    const double target_inflation = has_inflation_layer ? found_inflation_radius : 0.0;
    const double target_scaling = has_inflation_layer ? found_cost_scaling : 0.0;
    if (resolution != clearance_resolution_ ||
        target_inflation != inflation_radius_ || target_scaling != cost_scaling_factor_) {
      inflation_radius_ = target_inflation;
      cost_scaling_factor_ = target_scaling;
      clearance_checker_.Configure(resolution, inflation_radius_, cost_scaling_factor_);
      clearance_resolution_ = resolution;
    }
    clearance_checker_.SetFootprint(footprint_scratch_);
    const ForwardClearanceResult out = clearance_checker_.Evaluate(
        char_map, size_x, size_y, origin_x, origin_y, x, y, yaw, vx, wz, check_time);
    res.blocked = out.blocked;
    res.speed_scale = out.speed_scale;
    res.max_cost = out.max_cost;
    res.lateral_bias_m = out.lateral_bias_m;
    return res;
  }

  void PublishTelemetry(const rclcpp::Time& now,
                        const Pose2D& robot,
                        const TrackerCommand& cmd,
                        const geometry_msgs::msg::Twist& velocity,
                        double dt,
                        bool goal_checker_nudged,
                        bool blocked) {
    if (!telemetry_pub_ || !telemetry_pub_->is_activated() ||
        telemetry_pub_->get_subscription_count() == 0) {
      return;
    }
    const bool state_changed =
        blocked || goal_checker_nudged || cmd.goal_reached ||
        (cmd.rotating_to_start != last_rot_start_) ||
        (cmd.rotating_to_goal != last_rot_goal_);
    // Throttle routine frames to 20 Hz while emitting state transitions/blocks immediately.
    if (!state_changed && last_telemetry_time_.nanoseconds() > 0 &&
        (now - last_telemetry_time_).seconds() < 0.05) {
      return;
    }
    last_telemetry_time_ = now;
    last_rot_start_ = cmd.rotating_to_start;
    last_rot_goal_ = cmd.rotating_to_goal;

    char buf[384];
    const int n = std::snprintf(
        buf, sizeof(buf),
        "{\"x\":%.4f,\"y\":%.4f,\"yaw\":%.4f,\"cte\":%.4f,\"heading_err\":%.4f,"
        "\"rem_dist\":%.4f,\"vx\":%.4f,\"wz\":%.4f,\"meas_vx\":%.4f,\"meas_wz\":%.4f,"
        "\"dt\":%.4f,\"clearance_scale\":%.3f,\"rot_start\":%s,\"rot_goal\":%s,"
        "\"goal_reached\":%s,\"nudge\":%s,\"blocked\":%s}",
        robot.x, robot.y, robot.yaw, cmd.cross_track_error_m, cmd.heading_error_rad,
        cmd.remaining_dist_m, cmd.vx, cmd.wz, velocity.linear.x, velocity.angular.z,
        dt, clearance_speed_scale_,
        cmd.rotating_to_start ? "true" : "false",
        cmd.rotating_to_goal ? "true" : "false",
        cmd.goal_reached ? "true" : "false",
        goal_checker_nudged ? "true" : "false",
        blocked ? "true" : "false");
    if (n > 0) {
      std_msgs::msg::String msg;
      msg.data.assign(buf, static_cast<std::size_t>(std::min<int>(n, static_cast<int>(sizeof(buf) - 1))));
      telemetry_pub_->publish(std::move(msg));
    }
  }

  void ApplySpeedLimitLocked() {
    active_cfg_ = base_cfg_;
    if (has_speed_limit_ && std::isfinite(speed_limit_value_) && speed_limit_value_ > 0.0) {
      if (speed_limit_percentage_) {
        active_cfg_.max_linear_vel =
            base_cfg_.max_linear_vel * std::clamp(speed_limit_value_ / 100.0, 0.1, 1.0);
      } else {
        active_cfg_.max_linear_vel = std::min(base_cfg_.max_linear_vel, speed_limit_value_);
      }
      active_cfg_.min_linear_vel = std::min(base_cfg_.min_linear_vel, active_cfg_.max_linear_vel);
    }
    core_.SetConfig(active_cfg_);
    active_cfg_ = core_.Config();
  }

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("ExactPathTracker")};
  std::mutex state_mutex_;
  std::string global_frame_;
  geometry_msgs::msg::PoseStamped goal_pose_;
  bool has_goal_pose_{false};
  TrackerConfig base_cfg_;
  TrackerConfig active_cfg_;
  bool has_speed_limit_{false};
  double speed_limit_value_{0.0};
  bool speed_limit_percentage_{false};
  std::vector<Point2D> plan_pts_scratch_;
  ExactPathTrackerCore core_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_telemetry_time_{0, 0, RCL_ROS_TIME};
  bool last_rot_start_{false};
  bool last_rot_goal_{false};
  double transform_tolerance_{0.15};
  double collision_check_time_s_{0.55};
  mutable double inflation_radius_{0.55};
  mutable double cost_scaling_factor_{8.0};
  mutable double clearance_resolution_{-1.0};
  mutable ForwardClearanceChecker clearance_checker_;
  mutable std::vector<Point2D> footprint_scratch_;
  double clearance_speed_scale_{1.0};
  double lateral_bias_m_{0.0};
  std::mutex steer_mutex_;
  double latest_steer_avg_rad_{0.0};
  rclcpp::Time latest_steer_time_{0, 0, RCL_ROS_TIME};
  bool has_steer_feedback_{false};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr telemetry_pub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr steer_fb_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace umeonigiri_autonomy

PLUGINLIB_EXPORT_CLASS(umeonigiri_autonomy::ExactPathTracker, nav2_core::Controller)
