// High-speed C++17 ESP32 serial bridge for real-robot 4-DOF arm & gripper control.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"

#include "umeonigiri_moveit_config/grasp_core.hpp"

namespace
{

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GripperCommand = control_msgs::action::GripperCommand;
using GoalHandleArm = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
using GoalHandleGrip = rclcpp_action::ServerGoalHandle<GripperCommand>;

constexpr std::array<const char *, 4> kArmJoints = {
  "virtual_joint1", "virtual_joint2", "virtual_joint3", "virtual_joint4"};

class ArmSerialBridgeNode : public rclcpp::Node {
public:
  ArmSerialBridgeNode()
  : Node("arm_serial_bridge")
  {
    cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    // Default 100 Hz matches ESP32 MSTE_CONTROL_HZ for drift-free Hermite tracking.
    rate_hz_ = this->declare_parameter<double>("control_rate_hz", 100.0);
    // J1/J3/J4 are STS3235 360-deg bus servos (center 180 deg = step 2048);
    // J2 is DS 150 kg PWM shoulder pitch (center 90 deg = 1500 us).
    const auto centers = this->declare_parameter<std::vector<double>>(
        "servo_center_deg", {180.0, 90.0, 180.0, 180.0});
    const auto signs =
      this->declare_parameter<std::vector<double>>("servo_sign", {1.0, 1.0, 1.0, 1.0});
    const auto mins =
      this->declare_parameter<std::vector<int64_t>>("servo_min_tenths", {0, 0, 0, 0});
    const auto maxs =
      this->declare_parameter<std::vector<int64_t>>("servo_max_tenths", {3600, 1800, 3600, 3600});
    gripper_close_threshold_ = this->declare_parameter<double>("gripper_close_threshold_m", 0.015);

    for (size_t i = 0; i < 4; ++i) {
      axis_maps_[i].center_deg = (i < centers.size()) ? centers[i] : ((i == 1) ? 90.0 : 180.0);
      axis_maps_[i].sign = (i < signs.size()) ? signs[i] : 1.0;
      axis_maps_[i].min_tenths = (i < mins.size()) ? static_cast<int>(mins[i]) : 0;
      axis_maps_[i].max_tenths =
        (i < maxs.size()) ? static_cast<int>(maxs[i]) : ((i == 1) ? 1800 : 3600);
    }

    arm_pub_ = this->create_publisher<std_msgs::msg::Int16MultiArray>("/cmd_arm_joint", 10);
    grip_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/cmd_gripper", 10);
    js_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    arm_fb_sub_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
      "/arm_joint_feedback", 10,
      [this](const std_msgs::msg::Int16MultiArray::SharedPtr msg) {on_arm_feedback(msg);});
    rclcpp::SubscriptionOptions estop_opts;
    estop_opts.callback_group = cb_group_;
    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/estop", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg) {return;}
        estop_active_.store(msg->data, std::memory_order_release);
        if (msg->data) {
          ++traj_gen_;
          ++grip_gen_;
        }
      },
      estop_opts);

    arm_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
        this,
        "virtual_arm_controller/follow_joint_trajectory",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>) {
        if (estop_active_.load(std::memory_order_acquire)) {
          RCLCPP_WARN(this->get_logger(), "Rejected arm trajectory goal while E-STOP is active");
          return rclcpp_action::GoalResponse::REJECT;
        }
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
            execute_arm(gh);
          } catch (const std::exception & ex) {
            RCLCPP_ERROR(this->get_logger(), "Serial arm worker exception: %s", ex.what());
          } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Serial arm worker unknown exception.");
          }
        }).detach();
        },
        rcl_action_server_get_default_options(),
        cb_group_);

    grip_server_ = rclcpp_action::create_server<GripperCommand>(
        this,
        "virtual_gripper_controller/gripper_cmd",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const GripperCommand::Goal>) {
        if (estop_active_.load(std::memory_order_acquire)) {
          RCLCPP_WARN(this->get_logger(), "Rejected gripper goal while E-STOP is active");
          return rclcpp_action::GoalResponse::REJECT;
        }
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
            RCLCPP_ERROR(this->get_logger(), "Serial gripper worker exception: %s", ex.what());
          } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Serial gripper worker unknown exception.");
          }
        }).detach();
        },
        rcl_action_server_get_default_options(),
        cb_group_);

    js_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(16), [this]() {publish_joint_states();}, cb_group_);

    RCLCPP_INFO(
        this->get_logger(), "C++ arm_serial_bridge ready (%.0f Hz Hermite -> /cmd_arm_joint)",
        rate_hz_);
  }

private:
  void on_arm_feedback(const std_msgs::msg::Int16MultiArray::SharedPtr msg)
  {
    if (!msg || msg->data.size() < 4) {
      return;
    }
    const auto now_tp = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(mtx_);
    for (size_t i = 0; i < 4; ++i) {
      // Negative values (< 0) mark open-loop axes (e.g. J2 PWM) that keep commanded position.
      const int16_t raw = msg->data[i];
      if (raw >= 0 &&
        raw >= axis_maps_[i].min_tenths - 100 &&
        raw <= axis_maps_[i].max_tenths + 100)
      {
        feedback_pos_[i] = umeonigiri_grasp::servo_tenths_to_rad(raw, axis_maps_[i]);
        has_feedback_[i] = true;
        last_feedback_tp_[i] = now_tp;
      }
    }
  }

  void publish_joint_states()
  {
    umeonigiri_grasp::Joint4 q{};
    double grip = 0.0;
    const auto now_tp = std::chrono::steady_clock::now();
    constexpr auto kFeedbackStaleTimeout = std::chrono::milliseconds(250);
    {
      std::lock_guard<std::mutex> lk(mtx_);
      for (size_t i = 0; i < 4; ++i) {
        if (has_feedback_[i] && (now_tp - last_feedback_tp_[i]) > kFeedbackStaleTimeout) {
          has_feedback_[i] = false;
        }
        q[i] = has_feedback_[i] ? feedback_pos_[i] : current_pos_[i];
      }
      grip = gripper_pos_;
    }
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = this->get_clock()->now();
    msg.name = {
      "virtual_joint1",
      "virtual_joint2",
      "virtual_joint3",
      "virtual_joint4",
      "virtual_gripper_joint"};
    msg.position = {q[0], q[1], q[2], q[3], grip};
    js_pub_->publish(msg);
  }

  void send_arm_radians(const umeonigiri_grasp::Joint4 & q)
  {
    // Clamp to the single-source URDF mechanical limits from ArmGeometry.
    static const umeonigiri_grasp::ArmGeometry kGeom{};
    std_msgs::msg::Int16MultiArray msg;
    msg.data.resize(4);
    for (size_t i = 0; i < 4; ++i) {
      const auto [lo, hi] = kGeom.limits[i];
      const double safe_q = std::isfinite(q[i]) ? std::clamp(q[i], lo, hi) : 0.0;
      msg.data[i] = umeonigiri_grasp::rad_to_servo_tenths(safe_q, axis_maps_[i]);
    }
    arm_pub_->publish(msg);
  }

  void execute_arm(const std::shared_ptr<GoalHandleArm> gh)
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
    bool has_all_vel = !traj.points.empty();
    for (const auto & pt : traj.points) {
      const double t_pt =
        static_cast<double>(pt.time_from_start.sec) +
        static_cast<double>(pt.time_from_start.nanosec) * 1e-9;
      if (!std::isfinite(t_pt) || t_pt < 0.0 ||
        (!times_s.empty() && t_pt < times_s.back()))
      {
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
      q = umeonigiri_grasp::clamp_joint_limits(q);
      positions.push_back(q);

      if (has_all_vel) {
        bool pt_has_vel = true;
        umeonigiri_grasp::Joint4 v{};
        for (size_t j = 0; j < 4; ++j) {
          const size_t idx = static_cast<size_t>(idx_map[j]);
          if (idx >= pt.velocities.size() || !std::isfinite(pt.velocities[idx])) {
            pt_has_vel = false;
            break;
          }
          v[j] = pt.velocities[idx];
        }
        if (pt_has_vel) {
          velocities.push_back(v);
        } else {
          has_all_vel = false;
          velocities.clear();
        }
      }
    }

    const uint64_t my_gen = ++traj_gen_;
    const double total_s = times_s.empty() ? 0.0 : times_s.back();
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_)));
    const auto t0 = std::chrono::steady_clock::now();
    auto next_tick = t0;

    while (rclcpp::ok()) {
      if (estop_active_.load(std::memory_order_acquire)) {
        result->error_code = FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
        gh->abort(result);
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
      const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (!positions.empty()) {
        const auto interpolated = has_all_vel ?
          umeonigiri_grasp::interpolate_trajectory_hermite(times_s, positions, velocities,
            elapsed) :
          umeonigiri_grasp::interpolate_trajectory(times_s, positions, elapsed);
        static const umeonigiri_grasp::ArmGeometry kGeom{};
        auto command_q = interpolated;
        for (size_t i = 0; i < command_q.size(); ++i) {
          const auto [lo, hi] = kGeom.limits[i];
          command_q[i] = std::isfinite(command_q[i]) ?
            std::clamp(command_q[i], lo, hi) : 0.0;
        }
        {
          std::lock_guard<std::mutex> lk(mtx_);
          if (traj_gen_.load() != my_gen) {
            result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
            gh->abort(result);
            return;
          }
          current_pos_ = command_q;
          send_arm_radians(command_q);
        }
      }
      if (elapsed >= total_s) {
        break;
      }
      const auto now_tp = std::chrono::steady_clock::now();
      next_tick = std::max(next_tick + period, now_tp);
      std::this_thread::sleep_until(next_tick);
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
    // Wait briefly for closed-loop bus servos (axes with feedback) to settle within tolerance.
    if (!positions.empty()) {
      const auto & goal_q = positions.back();
      const auto settle_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(350);
      while (rclcpp::ok() && std::chrono::steady_clock::now() < settle_deadline) {
        if (gh->is_canceling() || traj_gen_.load() != my_gen) {
          break;
        }
        bool any_fb = false;
        bool settled = true;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          for (size_t i = 0; i < 4; ++i) {
            if (has_feedback_[i]) {
              any_fb = true;
              if (std::abs(feedback_pos_[i] - goal_q[i]) > 0.12) {
                settled = false;
              }
            }
          }
        }
        if (!any_fb || settled) {
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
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
    result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
    gh->succeed(result);
  }

  void execute_gripper(const std::shared_ptr<GoalHandleGrip> gh)
  {
    const uint64_t my_gen = grip_gen_.fetch_add(1) + 1;
    const double raw_pos = gh->get_goal()->command.position;
    const double target = std::isfinite(raw_pos) ? std::clamp(raw_pos, 0.0, 0.04) : 0.04;
    if (estop_active_.load(std::memory_order_acquire)) {
      auto res = std::make_shared<GripperCommand::Result>();
      res->position = target;
      res->reached_goal = false;
      gh->abort(res);
      return;
    }
    std_msgs::msg::UInt8 msg;
    msg.data = umeonigiri_grasp::gripper_pos_to_cmd(target, gripper_close_threshold_);
    grip_pub_->publish(msg);
    {
      std::lock_guard<std::mutex> lk(mtx_);
      gripper_pos_ = target;
    }
    const auto settle_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < settle_end) {
      if (gh->is_canceling()) {
        auto res = std::make_shared<GripperCommand::Result>();
        res->position = target;
        res->reached_goal = false;
        gh->canceled(res);
        return;
      }
      if (grip_gen_.load() != my_gen) {
        auto res = std::make_shared<GripperCommand::Result>();
        res->position = target;
        res->reached_goal = false;
        gh->abort(res);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!rclcpp::ok()) {
      return;
    }
    if (grip_gen_.load() != my_gen) {
      auto res = std::make_shared<GripperCommand::Result>();
      res->position = target;
      res->reached_goal = false;
      gh->abort(res);
      return;
    }
    auto res = std::make_shared<GripperCommand::Result>();
    res->position = target;
    res->reached_goal = true;
    gh->succeed(res);
  }

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::mutex mtx_;
  std::atomic<uint64_t> traj_gen_{0};
  std::atomic<uint64_t> grip_gen_{0};
  std::atomic<bool> estop_active_{false};
  double rate_hz_ = 100.0;
  double gripper_close_threshold_ = 0.015;
  std::array<umeonigiri_grasp::ServoAxisMap, 4> axis_maps_{};
  umeonigiri_grasp::Joint4 current_pos_{};
  umeonigiri_grasp::Joint4 feedback_pos_{};
  std::array<bool, 4> has_feedback_{false, false, false, false};
  std::array<std::chrono::steady_clock::time_point, 4> last_feedback_tp_{};
  double gripper_pos_ = 0.0;

  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr arm_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr grip_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr arm_fb_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr arm_server_;
  rclcpp_action::Server<GripperCommand>::SharedPtr grip_server_;
  rclcpp::TimerBase::SharedPtr js_timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmSerialBridgeNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
