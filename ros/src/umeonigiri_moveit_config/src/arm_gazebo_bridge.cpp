// High-speed C++17 Gazebo Harmonic bridge for 4-DOF arm + strict 3D grasp verification.
// Uses C1 cubic Hermite trajectory playback and sub-millimeter + wrist-pitch settling gates.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"
#include "umeonigiri_moveit_config/grasp_core.hpp"

namespace
{

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GripperCommand = control_msgs::action::GripperCommand;
using GoalHandleArm = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
using GoalHandleGrip = rclcpp_action::ServerGoalHandle<GripperCommand>;

constexpr std::array<const char *, 4> kArmJoints = {
  "virtual_joint1", "virtual_joint2", "virtual_joint3", "virtual_joint4"};
constexpr std::array<const char *, 2> kGripperJoints = {
  "virtual_gripper_joint", "virtual_gripper_right_joint"};
constexpr std::array<const char *, 6> kAllJoints = {
  "virtual_joint1",
  "virtual_joint2",
  "virtual_joint3",
  "virtual_joint4",
  "virtual_gripper_joint",
  "virtual_gripper_right_joint"};

std::string json_escape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) >= 0x20U) {out.push_back(c);}
        break;
    }
  }
  return out;
}

double finite_or(double v, double fallback = 0.0) noexcept
{
  return std::isfinite(v) ? v : fallback;
}

class ArmGazeboBridgeNode : public rclcpp::Node {
public:
  ArmGazeboBridgeNode()
  : Node("arm_gazebo_bridge")
  {
    cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    rate_hz_ = this->declare_parameter<double>("control_rate_hz", 50.0);
    cmd_rate_hz_ = this->declare_parameter<double>("cmd_publish_rate_hz", 50.0);
    cmd_keepalive_sec_ = this->declare_parameter<double>("cmd_keepalive_sec", 0.5);
    graspable_models_ = this->declare_parameter<std::vector<std::string>>(
        "graspable_models",
        std::vector<std::string>{"grasp_red_can", "grasp_green_bottle", "grasp_orange_box"});
    gripper_close_threshold_ = this->declare_parameter<double>("gripper_close_threshold_m", 0.015);
    settle_timeout_sec_ = this->declare_parameter<double>("settle_timeout_sec", 1.5);
    settle_tol_rad_ = this->declare_parameter<double>("settle_tolerance_rad", 0.0015);
    settle_tcp_tol_m_ = this->declare_parameter<double>("settle_tcp_tolerance_m", 0.0004);
    settle_pitch_tol_rad_ = this->declare_parameter<double>("settle_pitch_tolerance_rad", 0.0025);
    gripper_settle_sec_ = this->declare_parameter<double>("gripper_settle_sec", 0.20);
    grasp_xy_tol_ = this->declare_parameter<double>("grasp_xy_tolerance_m", 0.042);
    grasp_z_tol_ = this->declare_parameter<double>("grasp_z_tolerance_m", 0.055);
    arm_geom_.z0 = this->declare_parameter<double>("arm_z0_m", 0.1310);
    arm_geom_.l1 = this->declare_parameter<double>("arm_l1_m", 0.2860);
    arm_geom_.l2 = this->declare_parameter<double>("arm_l2_m", 0.2805);
    arm_geom_.l3 = this->declare_parameter<double>("arm_l3_m", 0.1172);
    mobile_odom_topic_ = this->declare_parameter<std::string>("mobile_base_odom_topic", "");
    const auto mount_vec = this->declare_parameter<std::vector<double>>(
        "arm_mount_xyz", std::vector<double>{0.0, 0.0, 0.0});
    if (mount_vec.size() == 3) {
      arm_mount_xyz_ = {mount_vec[0], mount_vec[1], mount_vec[2]};
    }

    for (const char * j : kAllJoints) {
      cmd_pos_[j] = 0.0;
      gz_pos_[j] = 0.0;
      gz_vel_[j] = 0.0;
    }
    cmd_pos_["virtual_gripper_joint"] = 0.04;
    cmd_pos_["virtual_gripper_right_joint"] = 0.04;
    gz_pos_ = cmd_pos_;

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    for (const char * j : kAllJoints) {
      cmd_pubs_[j] = this->create_publisher<std_msgs::msg::Float64>(
          std::string("/gz/arm/") + j + "/cmd_pos", cmd_qos);
    }
    for (const auto & m : graspable_models_) {
      attach_pubs_[m] = this->create_publisher<std_msgs::msg::Empty>("/gz/arm/attach/" + m, 10);
      detach_pubs_[m] = this->create_publisher<std_msgs::msg::Empty>("/gz/arm/detach/" + m, 10);
    }

    js_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    grasp_res_pub_ = this->create_publisher<std_msgs::msg::String>("/auto_grasp/grasp_result", 10);

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = cb_group_;

    gz_js_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/gz/arm/joint_states",
        10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_gz_joint_states(*msg);},
        sub_opts);

    world_poses_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
        "/gz/world/poses",
        10,
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {on_world_poses(*msg);},
        sub_opts);

    // Per-model PoseStamped subscriptions avoid ros_gz_bridge's empty child_frame_id bug (#172).
    for (const auto & model : graspable_models_) {
      auto sub = this->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/gz/model/" + model + "/pose",
          10,
        [this, model](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          const auto & p = msg->pose.position;
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            return;
          }
          std::lock_guard<std::mutex> lk(mtx_);
          model_poses_[model] = umeonigiri_grasp::Vec3{p.x, p.y, p.z};
          },
          sub_opts);
      model_pose_subs_.push_back(sub);
    }

    active_target_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/auto_grasp/active_target",
        10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        active_target_label_ = msg->data;
        },
        sub_opts);

    if (!mobile_odom_topic_.empty()) {
      odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          mobile_odom_topic_,
          10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          const auto & p = msg->pose.pose.position;
          const auto & q = msg->pose.pose.orientation;
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          !std::isfinite(q.x) || !std::isfinite(q.y) ||
          !std::isfinite(q.z) || !std::isfinite(q.w))
          {
            return;
          }
          const double siny = 2.0 * (q.w * q.z + q.x * q.y);
          const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
          const double yaw = std::atan2(siny, cosy);
          if (!std::isfinite(yaw)) {return;}
          std::lock_guard<std::mutex> lk(mtx_);
          base_x_ = p.x;
          base_y_ = p.y;
          base_z_ = p.z;
          base_yaw_ = yaw;
          },
          sub_opts);
    }

    arm_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
        this,
        "virtual_arm_controller/follow_joint_trajectory",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
      [](const std::shared_ptr<GoalHandleArm>) {
        return rclcpp_action::CancelResponse::ACCEPT;
        },
      [this](const std::shared_ptr<GoalHandleArm> gh) {
        auto weak_self = this->weak_from_this();
        std::thread([this, weak_self, gh]() {
          auto self = weak_self.lock();
          if (!self) {return;}
          try {
            execute_arm_trajectory(gh);
          } catch (const std::exception & ex) {
            RCLCPP_ERROR(this->get_logger(), "Arm trajectory worker exception: %s", ex.what());
          } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Arm trajectory worker unknown exception.");
          }
        }).detach();
        },
        rcl_action_server_get_default_options(),
        cb_group_);

    gripper_server_ = rclcpp_action::create_server<GripperCommand>(
        this,
        "virtual_gripper_controller/gripper_cmd",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const GripperCommand::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
      [](const std::shared_ptr<GoalHandleGrip>) {
        return rclcpp_action::CancelResponse::ACCEPT;
        },
      [this](const std::shared_ptr<GoalHandleGrip> gh) {
        auto weak_self = this->weak_from_this();
        std::thread([this, weak_self, gh]() {
          auto self = weak_self.lock();
          if (!self) {return;}
          try {
            execute_gripper(gh);
          } catch (const std::exception & ex) {
            RCLCPP_ERROR(this->get_logger(), "Gripper worker exception: %s", ex.what());
          } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Gripper worker unknown exception.");
          }
        }).detach();
        },
        rcl_action_server_get_default_options(),
        cb_group_);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_));
    pub_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {publish_loop();},
        cb_group_);

    RCLCPP_INFO(
        this->get_logger(),
        "C++ arm_gazebo_bridge ready (%.0f Hz Hermite, settle=%.4f rad / %.2f mm)",
        rate_hz_,
        settle_tol_rad_,
        settle_tcp_tol_m_ * 1000.0);
  }

private:
  double now_sec() const
  {
    const int64_t ns = this->get_clock()->now().nanoseconds();
    if (ns > 0) {
      return static_cast<double>(ns) * 1e-9;
    }
    return 0.0;
  }

  bool wait_for_sim_clock(double wall_timeout_sec = 20.0) const
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(wall_timeout_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (this->get_clock()->now().nanoseconds() > 0) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return this->get_clock()->now().nanoseconds() > 0;
  }

  void on_gz_joint_states(const sensor_msgs::msg::JointState & msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    bool any_valid = false;
    for (size_t i = 0; i < msg.name.size(); ++i) {
      auto it = gz_pos_.find(msg.name[i]);
      if (it != gz_pos_.end() && i < msg.position.size() && std::isfinite(msg.position[i])) {
        it->second = msg.position[i];
        any_valid = true;
        if (i < msg.velocity.size() && std::isfinite(msg.velocity[i])) {
          gz_vel_[msg.name[i]] = msg.velocity[i];
        }
      }
    }
    if (any_valid) {
      gz_received_ = true;
    }
  }

  void on_world_poses(const tf2_msgs::msg::TFMessage & msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    for (const auto & tf : msg.transforms) {
      auto model = umeonigiri_grasp::resolve_gz_pose_model(tf.child_frame_id, graspable_models_);
      const auto & t = tf.transform.translation;
      if (model.has_value() && std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z)) {
        model_poses_[*model] = umeonigiri_grasp::Vec3{t.x, t.y, t.z};
      }
    }
  }

  void publish_cmd_if_needed(size_t idx, double value, bool force)
  {
    const auto now_wall = std::chrono::steady_clock::now();
    const double min_period = 1.0 / std::max(1.0, cmd_rate_hz_);
    bool should_pub = force || !cmd_pub_init_[idx];
    if (!should_pub) {
      const double elapsed_wall =
        std::chrono::duration<double>(now_wall - last_pub_wall_[idx]).count();
      const bool changed = std::abs(value - last_pub_cmd_[idx]) > 1e-6;
      if ((changed && elapsed_wall >= min_period * 0.85) || elapsed_wall >= cmd_keepalive_sec_) {
        should_pub = true;
      }
    }
    if (should_pub) {
      std_msgs::msg::Float64 fmsg;
      fmsg.data = value;
      cmd_pubs_[kAllJoints[idx]]->publish(fmsg);
      last_pub_cmd_[idx] = value;
      last_pub_wall_[idx] = now_wall;
      cmd_pub_init_[idx] = true;
    }
  }

  void publish_loop()
  {
    std::array<double, kAllJoints.size()> cmds{};
    std::array<double, kAllJoints.size()> positions{};
    std::array<double, kAllJoints.size()> velocities{};
    {
      std::lock_guard<std::mutex> lk(mtx_);
      const auto & pos_src = gz_received_ ? gz_pos_ : cmd_pos_;
      for (size_t i = 0; i < kAllJoints.size(); ++i) {
        cmds[i] = cmd_pos_[kAllJoints[i]];
        positions[i] = pos_src.at(kAllJoints[i]);
        velocities[i] = gz_vel_[kAllJoints[i]];
      }
    }

    // Avoid flooding ros_gz_bridge / gz-transport with duplicate cmd_pos messages,
    // which otherwise builds a multi-second FIFO backlog under GUI/RViz/rosbag load.
    {
      std::lock_guard<std::mutex> clk(cmd_pub_mtx_);
      for (size_t i = 0; i < kAllJoints.size(); ++i) {
        publish_cmd_if_needed(i, cmds[i], false);
      }
    }

    // Publish /joint_states at up to 25 Hz during arm motion, or 2 Hz keepalive when stationary.
    const int js_div = std::max(1, static_cast<int>(std::llround(rate_hz_ / 25.0)));
    if ((++js_pub_tick_ % js_div) == 0) {
      // Protect keepalive state because publish_loop runs in a Reentrant callback group.
      std::lock_guard<std::mutex> jlk(js_pub_mtx_);
      const auto now_wall = std::chrono::steady_clock::now();
      bool changed = !js_pub_init_;
      if (!changed) {
        for (size_t i = 0; i < kAllJoints.size(); ++i) {
          if (std::abs(positions[i] - last_pub_js_pos_[i]) > 1e-4) {
            changed = true;
            break;
          }
        }
      }
      if (changed) {
        // Emit 3 extra post-settle frames at 25 Hz so JointStateInterpolator::is_stationary()
        // observes stillness immediately instead of waiting for the 2 Hz keepalive interval.
        js_post_settle_frames_ = 3;
      }
      const double elapsed =
        js_pub_init_ ? std::chrono::duration<double>(now_wall - last_js_pub_wall_).count() : 1.0;
      if (changed || js_post_settle_frames_ > 0 || elapsed >= cmd_keepalive_sec_) {
        sensor_msgs::msg::JointState js;
        js.header.stamp = this->get_clock()->now();
        js.name.assign(kAllJoints.begin(), kAllJoints.end());
        js.position.assign(positions.begin(), positions.end());
        js.velocity.assign(velocities.begin(), velocities.end());
        js_pub_->publish(js);
        last_pub_js_pos_ = positions;
        last_js_pub_wall_ = now_wall;
        js_pub_init_ = true;
        if (!changed && js_post_settle_frames_ > 0) {
          --js_post_settle_frames_;
        }
      }
    }
  }

  void execute_arm_trajectory(const std::shared_ptr<GoalHandleArm> gh)
  {
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    const auto & traj = gh->get_goal()->trajectory;
    if (traj.points.empty() || traj.joint_names.empty()) {
      result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
      gh->abort(result);
      return;
    }

    std::array<int, 4> idx_map = {-1, -1, -1, -1};
    for (size_t i = 0; i < traj.joint_names.size(); ++i) {
      for (size_t j = 0; j < 4; ++j) {
        if (traj.joint_names[i] == kArmJoints[j]) {
          idx_map[j] = static_cast<int>(i);
        }
      }
    }
    for (int idx : idx_map) {
      if (idx < 0) {
        RCLCPP_ERROR(this->get_logger(), "Trajectory missing one or more required arm joints.");
        result->error_code = FollowJointTrajectory::Result::INVALID_JOINTS;
        gh->abort(result);
        return;
      }
    }

    std::vector<double> times_s;
    std::vector<umeonigiri_grasp::Joint4> positions;
    std::vector<umeonigiri_grasp::Joint4> velocities;
    times_s.reserve(traj.points.size());
    positions.reserve(traj.points.size());
    velocities.reserve(traj.points.size());
    bool has_all_vel = true;

    for (const auto & pt : traj.points) {
      const double t_pt =
        static_cast<double>(pt.time_from_start.sec) +
        static_cast<double>(pt.time_from_start.nanosec) * 1e-9;
      if (!std::isfinite(t_pt) || t_pt < 0.0 ||
        (!times_s.empty() && t_pt < times_s.back()))
      {
        RCLCPP_ERROR(this->get_logger(), "Trajectory has invalid or non-monotonic timestamps.");
        result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
        gh->abort(result);
        return;
      }
      times_s.push_back(t_pt);
      umeonigiri_grasp::Joint4 q{};
      for (size_t j = 0; j < 4; ++j) {
        const size_t idx = static_cast<size_t>(idx_map[j]);
        if (idx >= pt.positions.size() || !std::isfinite(pt.positions[idx])) {
          result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
          gh->abort(result);
          return;
        }
        q[j] = pt.positions[idx];
      }
      q = umeonigiri_grasp::clamp_joint_limits(q, arm_geom_);
      positions.push_back(q);

      if (has_all_vel) {
        umeonigiri_grasp::Joint4 v{};
        bool ok = true;
        for (size_t j = 0; j < 4; ++j) {
          const size_t idx = static_cast<size_t>(idx_map[j]);
          if (idx >= pt.velocities.size() || !std::isfinite(pt.velocities[idx])) {
            ok = false;
            break;
          }
          v[j] = pt.velocities[idx];
        }
        if (ok) {
          velocities.push_back(v);
        } else {
          has_all_vel = false;
          velocities.clear();
        }
      }
    }

    if (!wait_for_sim_clock(15.0)) {
      if (!rclcpp::ok()) {
        return;
      }
      RCLCPP_ERROR(this->get_logger(), "Simulation clock not active; aborting trajectory.");
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      gh->abort(result);
      return;
    }

    const uint64_t my_gen = ++traj_gen_;
    const double duration = times_s.back();
    const auto sleep_dur = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_));
    const double start_t = now_sec();
    const auto wall_traj_deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(std::max(10.0, duration * 5.0 + 5.0));

    while (rclcpp::ok()) {
      if (gh->is_canceling()) {
        result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
        gh->canceled(result);
        return;
      }
      if (traj_gen_.load() != my_gen) {
        result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
        gh->abort(result);
        return;
      }
      if (std::chrono::steady_clock::now() >= wall_traj_deadline) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Trajectory playback wall-clock timeout (sim clock stalled); aborting.");
        result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
        gh->abort(result);
        return;
      }
      const double elapsed = std::max(0.0, now_sec() - start_t);
      const double t_query = std::min(elapsed, duration);
      const auto sample = has_all_vel ?
        umeonigiri_grasp::interpolate_trajectory_hermite(times_s, positions, velocities, t_query) :
        umeonigiri_grasp::interpolate_trajectory(times_s, positions, t_query);
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (traj_gen_.load() != my_gen) {
          result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
          gh->abort(result);
          return;
        }
        for (size_t j = 0; j < 4; ++j) {
          cmd_pos_[kArmJoints[j]] = umeonigiri_grasp::clamp_joint_limits(sample, arm_geom_)[j];
        }
      }
      if (elapsed >= duration) {
        break;
      }
      std::this_thread::sleep_for(sleep_dur);
    }

    if (!rclcpp::ok()) {
      return;
    }
    if (gh->is_canceling()) {
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      gh->canceled(result);
      return;
    }
    if (traj_gen_.load() != my_gen) {
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      gh->abort(result);
      return;
    }

    // Flush exact final target immediately so settling never waits on throttle/keepalive.
    {
      std::lock_guard<std::mutex> clk(cmd_pub_mtx_);
      for (size_t j = 0; j < 4; ++j) {
        publish_cmd_if_needed(j, positions.back()[j], true);
      }
    }

    bool has_gz = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      has_gz = gz_received_;
    }
    if (!has_gz) {
      RCLCPP_ERROR(
          this->get_logger(),
          "No /gz/arm/joint_states feedback; aborting unverified trajectory.");
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      gh->abort(result);
      return;
    }

    const double settle_deadline = now_sec() + settle_timeout_sec_;
    const auto wall_settle_deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(std::max(5.0, settle_timeout_sec_ * 5.0 + 2.0));
    const auto final_target = positions.back();
    const auto target_fk = umeonigiri_grasp::forward_kinematics_4dof(final_target, arm_geom_);
    const double target_pitch = umeonigiri_grasp::wrist_pitch_rad(final_target);

    bool converged = false;
    umeonigiri_grasp::Joint4 last_errs{};
    while (rclcpp::ok() && now_sec() < settle_deadline &&
      std::chrono::steady_clock::now() < wall_settle_deadline)
    {
      if (gh->is_canceling()) {
        result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
        gh->canceled(result);
        return;
      }
      if (traj_gen_.load() != my_gen) {
        result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
        gh->abort(result);
        return;
      }
      umeonigiri_grasp::Joint4 cur_q{};
      double max_vel = 0.0;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t j = 0; j < 4; ++j) {
          cur_q[j] = gz_pos_[kArmJoints[j]];
          max_vel = std::max(max_vel, std::abs(gz_vel_[kArmJoints[j]]));
        }
      }
      double max_err = 0.0;
      for (size_t j = 0; j < 4; ++j) {
        last_errs[j] = cur_q[j] - final_target[j];
        max_err = std::max(max_err, std::abs(last_errs[j]));
      }
      const double pitch_err = std::abs(umeonigiri_grasp::wrist_pitch_error_rad(cur_q,
          target_pitch));
      if (max_err < settle_tol_rad_ && pitch_err < settle_pitch_tol_rad_ && max_vel < 0.03) {
        converged = true;
        break;
      }
      if (max_err < 0.008 && pitch_err < settle_pitch_tol_rad_ && max_vel < 0.02) {
        const auto cur_fk = umeonigiri_grasp::forward_kinematics_4dof(cur_q, arm_geom_);
        const double tcp_err = std::sqrt(
          (cur_fk.x - target_fk.x) * (cur_fk.x - target_fk.x) +
          (cur_fk.y - target_fk.y) * (cur_fk.y - target_fk.y) +
          (cur_fk.z - target_fk.z) * (cur_fk.z - target_fk.z));
        if (tcp_err < settle_tcp_tol_m_) {
          converged = true;
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    if (!rclcpp::ok()) {
      return;
    }
    if (gh->is_canceling()) {
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      gh->canceled(result);
      return;
    }
    if (traj_gen_.load() != my_gen) {
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      gh->abort(result);
      return;
    }

    if (!converged) {
      RCLCPP_ERROR(
          this->get_logger(),
          "Gazebo joints did not converge (j1=%+.4f, j2=%+.4f, j3=%+.4f, j4=%+.4f rad); aborting.",
          last_errs[0],
          last_errs[1],
          last_errs[2],
          last_errs[3]);
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      gh->abort(result);
      return;
    }

    result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
    gh->succeed(result);
  }

  void execute_gripper(const std::shared_ptr<GoalHandleGrip> gh)
  {
    const double raw_pos = gh->get_goal()->command.position;
    const double target = std::isfinite(raw_pos) ? std::clamp(raw_pos, 0.0, 0.04) : 0.04;
    if (!wait_for_sim_clock(15.0)) {
      if (!rclcpp::ok()) {
        return;
      }
      RCLCPP_ERROR(this->get_logger(), "Simulation clock not active; aborting gripper command.");
      auto res = std::make_shared<GripperCommand::Result>();
      res->position = target;
      res->reached_goal = false;
      gh->abort(res);
      return;
    }
    const uint64_t my_grip_gen = ++grip_gen_;
    std::string label;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      cmd_pos_["virtual_gripper_joint"] = target;
      cmd_pos_["virtual_gripper_right_joint"] = target;
      label = active_target_label_;
    }
    {
      std::lock_guard<std::mutex> clk(cmd_pub_mtx_);
      publish_cmd_if_needed(kArmJoints.size(), target, true);
      publish_cmd_if_needed(kArmJoints.size() + 1, target, true);
    }

    const double wait_end = now_sec() + gripper_settle_sec_;
    const auto wall_wait_end = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(std::max(1.0, gripper_settle_sec_ * 5.0 + 1.0));
    while (rclcpp::ok() && now_sec() < wait_end &&
      std::chrono::steady_clock::now() < wall_wait_end)
    {
      if (gh->is_canceling()) {
        auto res = std::make_shared<GripperCommand::Result>();
        res->position = target;
        res->reached_goal = false;
        gh->canceled(res);
        return;
      }
      if (grip_gen_.load() != my_grip_gen) {
        auto res = std::make_shared<GripperCommand::Result>();
        res->position = target;
        res->reached_goal = false;
        gh->abort(res);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!rclcpp::ok()) {
      return;
    }
    if (gh->is_canceling()) {
      auto res = std::make_shared<GripperCommand::Result>();
      res->position = target;
      res->reached_goal = false;
      gh->canceled(res);
      return;
    }
    if (grip_gen_.load() != my_grip_gen) {
      auto res = std::make_shared<GripperCommand::Result>();
      res->position = target;
      res->reached_goal = false;
      gh->abort(res);
      return;
    }

    if (target <= gripper_close_threshold_) {
      umeonigiri_grasp::Joint4 joints{};
      std::unordered_map<std::string, umeonigiri_grasp::Vec3> poses;
      double bx = 0.0, by = 0.0, bz = 0.0, byaw = 0.0;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        const auto & src = gz_received_ ? gz_pos_ : cmd_pos_;
        for (size_t j = 0; j < 4; ++j) {
          joints[j] = src.at(kArmJoints[j]);
        }
        poses = model_poses_;
        bx = base_x_;
        by = base_y_;
        bz = base_z_;
        byaw = base_yaw_;
      }

      const auto fk = umeonigiri_grasp::forward_kinematics_4dof(joints, arm_geom_);
      // Transform TCP from virtual_arm_base_link into Gazebo world frame when mounted on a mobile base.
      const double local_x = arm_mount_xyz_[0] + fk.x;
      const double local_y = arm_mount_xyz_[1] + fk.y;
      const double local_z = arm_mount_xyz_[2] + fk.z;
      const double cy = std::cos(byaw);
      const double sy = std::sin(byaw);
      const umeonigiri_grasp::Vec3 tcp_world{
        bx + cy * local_x - sy * local_y,
        by + sy * local_x + cy * local_y,
        bz + local_z};
      const double pitch_err_deg =
        std::abs(umeonigiri_grasp::wrist_pitch_error_rad(joints, umeonigiri_grasp::kPi)) *
        (180.0 / umeonigiri_grasp::kPi);
      const auto pref = umeonigiri_grasp::map_label_to_model(label, graspable_models_);
      const auto cap = umeonigiri_grasp::evaluate_grasp_capture(
          tcp_world,
          poses,
          graspable_models_,
          grasp_xy_tol_,
          grasp_z_tol_,
          pref.value_or(""));

      if (cap.attached && attach_pubs_.count(cap.model)) {
        attach_pubs_[cap.model]->publish(std_msgs::msg::Empty());
        {
          std::lock_guard<std::mutex> lk(mtx_);
          attached_model_ = cap.model;
        }
        // Brief settle so Gazebo DetachableJoint locks before vertical lift.
        const double lock_end = now_sec() + 0.04;
        const auto wall_lock_end =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        while (rclcpp::ok() && now_sec() < lock_end &&
          std::chrono::steady_clock::now() < wall_lock_end)
        {
          if (gh->is_canceling()) {
            auto res = std::make_shared<GripperCommand::Result>();
            res->position = target;
            res->reached_goal = false;
            gh->canceled(res);
            return;
          }
          if (grip_gen_.load() != my_grip_gen) {
            auto res = std::make_shared<GripperCommand::Result>();
            res->position = target;
            res->reached_goal = false;
            gh->abort(res);
            return;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        RCLCPP_INFO(
            this->get_logger(),
            "GRASP VERIFIED & ATTACHED: %s (err=%.2f mm, dxy=%.2f mm, dz=%.2f mm, pitch_err=%.2f deg)",
            cap.model.c_str(),
            cap.error_mm,
            cap.d_xy_mm,
            cap.d_z_mm,
            pitch_err_deg);
      } else {
        RCLCPP_WARN(
            this->get_logger(),
            "GRASP NOT ATTACHED: %s (nearest=%s, dxy=%.2f mm, dz=%.2f mm, pitch_err=%.2f deg)",
            cap.reason.c_str(),
            cap.nearest_model.c_str(),
            cap.d_xy_mm,
            cap.d_z_mm,
            pitch_err_deg);
      }

      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "{\"attached\":" << (cap.attached ? "true" : "false")
          << ",\"model\":\"" << json_escape(cap.model) << "\""
          << ",\"reason\":\"" << json_escape(cap.reason) << "\""
          << ",\"nearest_model\":\"" << json_escape(cap.nearest_model) << "\""
          << ",\"error_mm\":" << std::setprecision(2) << finite_or(cap.error_mm, -1.0)
          << ",\"d_xy_mm\":" << finite_or(cap.d_xy_mm, -1.0)
          << ",\"d_z_mm\":" << finite_or(cap.d_z_mm, -1.0)
          << ",\"wrist_pitch_err_deg\":" << std::setprecision(3) << finite_or(pitch_err_deg, 0.0)
          << ",\"tcp_xyz\":[" << std::setprecision(4)
          << finite_or(cap.tcp_xyz[0]) << "," << finite_or(cap.tcp_xyz[1]) << ","
          << finite_or(cap.tcp_xyz[2]) << "]}";
      std_msgs::msg::String res_msg;
      res_msg.data = oss.str();
      grasp_res_pub_->publish(res_msg);
    } else {
      std::string to_detach;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        to_detach = attached_model_;
        attached_model_.clear();
      }
      if (!to_detach.empty() && detach_pubs_.count(to_detach)) {
        detach_pubs_[to_detach]->publish(std_msgs::msg::Empty());
        RCLCPP_INFO(this->get_logger(), "Detached Gazebo grasp object: %s", to_detach.c_str());
      } else {
        for (auto & [name, pub] : detach_pubs_) {
          pub->publish(std_msgs::msg::Empty());
        }
      }
    }

    if (!rclcpp::ok()) {
      return;
    }
    auto result = std::make_shared<GripperCommand::Result>();
    result->position = target;
    result->reached_goal = true;
    gh->succeed(result);
  }

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::mutex mtx_;
  std::mutex cmd_pub_mtx_;
  std::mutex js_pub_mtx_;
  std::atomic<uint64_t> traj_gen_{0};
  std::atomic<uint64_t> grip_gen_{0};

  double rate_hz_ = 100.0;
  std::atomic<int> js_pub_tick_{0};
  double cmd_rate_hz_ = 50.0;
  double cmd_keepalive_sec_ = 0.5;
  std::array<double, kAllJoints.size()> last_pub_cmd_{};
  std::array<std::chrono::steady_clock::time_point, kAllJoints.size()> last_pub_wall_{};
  std::array<bool, kAllJoints.size()> cmd_pub_init_{};
  std::array<double, kAllJoints.size()> last_pub_js_pos_{};
  std::chrono::steady_clock::time_point last_js_pub_wall_{};
  bool js_pub_init_ = false;
  int js_post_settle_frames_ = 0;
  std::vector<std::string> graspable_models_;
  double gripper_close_threshold_ = 0.015;
  double settle_timeout_sec_ = 1.5;
  double settle_tol_rad_ = 0.0015;
  double settle_tcp_tol_m_ = 0.0004;
  double settle_pitch_tol_rad_ = 0.0025;
  double gripper_settle_sec_ = 0.20;
  double grasp_xy_tol_ = 0.042;
  double grasp_z_tol_ = 0.055;
  umeonigiri_grasp::ArmGeometry arm_geom_;
  std::string mobile_odom_topic_;
  std::array<double, 3> arm_mount_xyz_{0.0, 0.0, 0.0};
  double base_x_ = 0.0;
  double base_y_ = 0.0;
  double base_z_ = 0.0;
  double base_yaw_ = 0.0;

  std::unordered_map<std::string, double> cmd_pos_;
  std::unordered_map<std::string, double> gz_pos_;
  std::unordered_map<std::string, double> gz_vel_;
  bool gz_received_ = false;
  std::unordered_map<std::string, umeonigiri_grasp::Vec3> model_poses_;
  std::string active_target_label_;
  std::string attached_model_;

  std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> cmd_pubs_;
  std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr> attach_pubs_;
  std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr> detach_pubs_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr grasp_res_pub_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gz_js_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr world_poses_sub_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> model_pose_subs_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr active_target_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr arm_server_;
  rclcpp_action::Server<GripperCommand>::SharedPtr gripper_server_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmGazeboBridgeNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
