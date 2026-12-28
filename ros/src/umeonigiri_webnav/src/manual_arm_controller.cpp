// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/manual_arm_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "umeonigiri_webnav/arm_manual.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;
using umeonigiri_grasp::ArmGeometry;
using umeonigiri_grasp::Joint4;
using umeonigiri_grasp::TrajectoryPoint4;
using umeonigiri_grasp::Vec3;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GripperCommand = control_msgs::action::GripperCommand;
using ArmClient = rclcpp_action::Client<FollowJointTrajectory>;
using GripClient = rclcpp_action::Client<GripperCommand>;
using ArmGoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
using GripGoalHandle = rclcpp_action::ClientGoalHandle<GripperCommand>;

constexpr auto kGateStale = std::chrono::seconds(3);
constexpr auto kFeedbackStale = std::chrono::seconds(2);
constexpr auto kTelemetryStale = std::chrono::seconds(3);
constexpr auto kServerWait = std::chrono::milliseconds(500);
constexpr auto kGoalResponseTimeout = std::chrono::milliseconds(1000);
constexpr std::array<const char*, 4> kJointNames = {
    "virtual_joint1", "virtual_joint2", "virtual_joint3", "virtual_joint4"};
constexpr const char* kGripperJointName = "virtual_gripper_joint";

json JointArrayJson(const Joint4& values) {
  return json::array({values[0], values[1], values[2], values[3]});
}

json GeometryJson(const ArmGeometry& geom) {
  json limits = json::array();
  for (const auto& limit : geom.limits) {
    limits.push_back(json::array({limit.first, limit.second}));
  }
  const arm_manual::WorkspaceBounds box = arm_manual::workspace_bounds(geom);
  return json{
      {"z0", geom.z0},
      {"l1", geom.l1},
      {"l2", geom.l2},
      {"l3", geom.l3},
      {"limits", limits},
      {"max_vel", json::array({geom.max_vel[0], geom.max_vel[1], geom.max_vel[2], geom.max_vel[3]})},
      {"max_acc", json::array({geom.max_acc[0], geom.max_acc[1], geom.max_acc[2], geom.max_acc[3]})},
      {"gripper_min_m", arm_manual::kGripperMinM},
      {"gripper_max_m", arm_manual::kGripperMaxM},
      {"workspace", json{
                        {"min_x", box.min_x},
                        {"max_x", box.max_x},
                        {"min_y", box.min_y},
                        {"max_y", box.max_y},
                        {"min_z", box.min_z},
                        {"max_z", box.max_z},
                        {"max_reach", box.max_reach},
                    }},
      {"joint_names", json::array({kJointNames[0], kJointNames[1], kJointNames[2], kJointNames[3]})},
  };
}

bool ReadFiniteNumber(const json& body, const char* key, double* out) {
  if (!body.contains(key) || !body[key].is_number()) return false;
  *out = body[key].get<double>();
  return std::isfinite(*out);
}

double AgeSeconds(std::chrono::steady_clock::time_point then,
                  std::chrono::steady_clock::time_point now) {
  return std::max(0.0, std::chrono::duration<double>(now - then).count());
}

std::string BaseStateOf(const std::string& raw) {
  const auto colon = raw.find(':');
  return colon == std::string::npos ? raw : raw.substr(0, colon);
}

builtin_interfaces::msg::Duration ToDurationMsg(double seconds) {
  builtin_interfaces::msg::Duration out;
  const double clamped = std::max(0.0, seconds);
  const auto ns = static_cast<int64_t>(std::llround(clamped * 1e9));
  out.sec = static_cast<int32_t>(ns / 1000000000LL);
  out.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return out;
}

}  // namespace

struct ManualArmController::Impl : std::enable_shared_from_this<Impl> {
  explicit Impl(std::shared_ptr<rclcpp::Node> node) : node_(std::move(node)) {}

  void Setup() {
    auto weak = weak_from_this();
    joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 20,
        [weak](const sensor_msgs::msg::JointState::SharedPtr msg) {
          if (auto self = weak.lock()) self->OnJointState(*msg);
        });
    gate_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/auto_grasp/geometry_verified", 10,
        [weak](const std_msgs::msg::Bool::SharedPtr msg) {
          if (auto self = weak.lock()) self->OnGate(msg->data);
        });
    estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/estop", 10,
        [weak](const std_msgs::msg::Bool::SharedPtr msg) {
          if (auto self = weak.lock()) self->OnEstop(msg->data);
        });
    telemetry_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/auto_grasp/telemetry", 10,
        [weak](const std_msgs::msg::String::SharedPtr msg) {
          if (auto self = weak.lock()) self->OnTelemetry(msg->data);
        });
    arm_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        node_, "virtual_arm_controller/follow_joint_trajectory");
    grip_client_ =
        rclcpp_action::create_client<GripperCommand>(node_, "virtual_gripper_controller/gripper_cmd");
  }

  void OnJointState(const sensor_msgs::msg::JointState& msg) {
    std::array<bool, 4> found = {false, false, false, false};
    Joint4 joints = joints_;
    bool found_gripper = false;
    double gripper = gripper_m_;
    const size_t count = std::min(msg.name.size(), msg.position.size());
    for (size_t i = 0; i < count; ++i) {
      for (size_t j = 0; j < 4; ++j) {
        if (msg.name[i] == kJointNames[j] && std::isfinite(msg.position[i])) {
          joints[j] = msg.position[i];
          found[j] = true;
        }
      }
      if (msg.name[i] == kGripperJointName && std::isfinite(msg.position[i])) {
        gripper = msg.position[i];
        found_gripper = true;
      }
    }
    if (!(found[0] && found[1] && found[2] && found[3])) return;
    std::lock_guard<std::mutex> lock(mutex_);
    joints_ = joints;
    has_joints_ = true;
    joints_at_ = std::chrono::steady_clock::now();
    if (found_gripper) {
      gripper_m_ = gripper;
      has_gripper_ = true;
    }
  }

  void OnGate(bool verified) {
    std::lock_guard<std::mutex> lock(mutex_);
    geometry_verified_ = verified;
    has_gate_ = true;
    gate_at_ = std::chrono::steady_clock::now();
  }

  void OnTelemetry(const std::string& raw) {
    auto parsed = json::parse(raw, nullptr, false);
    if (parsed.is_discarded() || !parsed.is_object()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (parsed.contains("busy") && parsed["busy"].is_boolean()) {
      telemetry_busy_ = parsed["busy"].get<bool>();
    }
    if (parsed.contains("state") && parsed["state"].is_string()) {
      telemetry_state_ = parsed["state"].get<std::string>();
    }
    has_telemetry_ = true;
    telemetry_at_ = std::chrono::steady_clock::now();
  }

  void OnEstop(bool engaged) {
    ArmGoalHandle::SharedPtr arm_handle;
    GripGoalHandle::SharedPtr grip_handle;
    ArmClient::SharedPtr arm_client;
    GripClient::SharedPtr grip_client;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      estop_active_ = engaged;
      if (engaged) {
        ++generation_;
        arm_active_ = false;
        grip_active_ = false;
        arm_handle = arm_handle_;
        grip_handle = grip_handle_;
        arm_handle_.reset();
        grip_handle_.reset();
        last_error_ = "E-STOP により停止しました";
        arm_client = arm_client_;
        grip_client = grip_client_;
      }
    }
    if (engaged) {
      if (arm_handle && arm_client) {
        auto future = arm_client->async_cancel_goal(arm_handle);
        (void)future;
      }
      if (grip_handle && grip_client) {
        auto future = grip_client->async_cancel_goal(grip_handle);
        (void)future;
      }
    }
  }

  bool AutoBusyLocked() const {
    if (telemetry_busy_) return true;
    if (telemetry_state_.empty()) return false;
    const std::string base = BaseStateOf(telemetry_state_);
    return base != "SEARCHING" && base != "MISSION_COMPLETE" && base != "ERROR" && base != "IDLE";
  }

  std::string ApplyBlockReasonLocked(std::chrono::steady_clock::time_point now) const {
    if (stopped_) return "手動アーム操作は停止されています";
    if (estop_active_) return "E-STOP 中は手動操作できません";
    if (!has_gate_ || AgeSeconds(gate_at_, now) > std::chrono::duration<double>(kGateStale).count()) {
      return "自動把持ノードの安全ゲートを取得できません";
    }
    if (!geometry_verified_) return "geometry_verified=false のため手動アーム操作は無効です";
    if (!has_joints_ ||
        AgeSeconds(joints_at_, now) > std::chrono::duration<double>(kFeedbackStale).count()) {
      return "関節フィードバックがありません";
    }
    if (!has_telemetry_ ||
        AgeSeconds(telemetry_at_, now) > std::chrono::duration<double>(kTelemetryStale).count()) {
      return "自動把持ノードのテレメトリを取得できません";
    }
    if (AutoBusyLocked()) return "自動把持の実行中は手動操作できません";
    if (arm_active_ || grip_active_) return "アーム動作中です";
    if (!arm_client_ || !grip_client_) return "ロボットアームに接続されていません";
    return "";
  }

  void CancelHandle(const ArmGoalHandle::SharedPtr& handle) {
    ArmClient::SharedPtr client;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      client = arm_client_;
    }
    if (handle && client) {
      auto future = client->async_cancel_goal(handle);
      (void)future;
    }
  }

  void CancelGripHandle(const GripGoalHandle::SharedPtr& handle) {
    GripClient::SharedPtr client;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      client = grip_client_;
    }
    if (handle && client) {
      auto future = client->async_cancel_goal(handle);
      (void)future;
    }
  }

  void AbortGeneration(uint64_t gen, const std::string& error) {
    ArmGoalHandle::SharedPtr arm_handle;
    GripGoalHandle::SharedPtr grip_handle;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (gen != generation_) return;
      ++generation_;
      arm_active_ = false;
      grip_active_ = false;
      arm_handle = arm_handle_;
      grip_handle = grip_handle_;
      arm_handle_.reset();
      grip_handle_.reset();
      last_error_ = error;
    }
    CancelHandle(arm_handle);
    CancelGripHandle(grip_handle);
  }

  std::string StopMotionImpl() {
    ArmGoalHandle::SharedPtr arm_handle;
    GripGoalHandle::SharedPtr grip_handle;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++generation_;
      arm_active_ = false;
      grip_active_ = false;
      arm_handle = arm_handle_;
      grip_handle = grip_handle_;
      arm_handle_.reset();
      grip_handle_.reset();
      last_error_.clear();
    }
    CancelHandle(arm_handle);
    CancelGripHandle(grip_handle);
    return "";
  }

  json StatusImpl() const {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    const double gate_age = has_gate_ ? AgeSeconds(gate_at_, now) : -1.0;
    const double feedback_age = has_joints_ ? AgeSeconds(joints_at_, now) : -1.0;
    const double telemetry_age = has_telemetry_ ? AgeSeconds(telemetry_at_, now) : -1.0;
    const bool gate_ok = has_gate_ && geometry_verified_ &&
                         gate_age <= std::chrono::duration<double>(kGateStale).count();
    const bool feedback_ok =
        has_joints_ && feedback_age <= std::chrono::duration<double>(kFeedbackStale).count();
    const bool telemetry_ok =
        has_telemetry_ && telemetry_age <= std::chrono::duration<double>(kTelemetryStale).count();
    const bool auto_busy = telemetry_ok && AutoBusyLocked();
    const bool moving = arm_active_ || grip_active_;
    const auto fk = umeonigiri_grasp::forward_kinematics_4dof(joints_, geom_);
    return json{
        {"available", !stopped_},
        {"gate_ok", gate_ok},
        {"geometry_verified", geometry_verified_},
        {"feedback_ok", feedback_ok},
        {"telemetry_ok", telemetry_ok},
        {"estop", estop_active_},
        {"auto_busy", auto_busy},
        {"auto_state", telemetry_state_},
        {"moving", moving},
        {"arm_moving", arm_active_},
        {"gripper_moving", grip_active_},
        {"last_error", last_error_},
        {"joints_rad", JointArrayJson(joints_)},
        {"gripper_m", has_gripper_ ? gripper_m_ : 0.0},
        {"gripper_feedback_ok", has_gripper_},
        {"tcp_m", json::array({fk.x, fk.y, fk.z})},
        {"gate_age_s", gate_age},
        {"feedback_age_s", feedback_age},
        {"telemetry_age_s", telemetry_age},
        {"geometry", GeometryJson(geom_)},
    };
  }

  std::string ApplyImpl(const json& target) {
    std::lock_guard<std::mutex> apply_lock(apply_mutex_);
    if (!target.is_object()) return "目標値が不正です";
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double j4 = 0.0;
    double gripper = 0.0;
    double speed = 0.0;
    if (!ReadFiniteNumber(target, "x", &x) || !ReadFiniteNumber(target, "y", &y) ||
        !ReadFiniteNumber(target, "z", &z) || !ReadFiniteNumber(target, "j4", &j4) ||
        !ReadFiniteNumber(target, "gripper", &gripper) ||
        !ReadFiniteNumber(target, "speed", &speed)) {
      return "x,y,z,j4,gripper,speed は有限数値で指定してください";
    }
    gripper = arm_manual::clamp_gripper(gripper);
    speed = std::clamp(speed, 0.05, 1.0);
    const Vec3 target_xyz{x, y, z};
    if (!arm_manual::inside_workspace(target_xyz, geom_)) {
      return "目標位置がワークスペース外です";
    }

    Joint4 start_q{};
    double start_gripper = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::string reason = ApplyBlockReasonLocked(std::chrono::steady_clock::now());
      if (!reason.empty()) return reason;
      start_q = joints_;
      start_gripper = has_gripper_ ? gripper_m_ : 0.0;
    }

    const auto goal_opt =
        arm_manual::solve_position_ik_fixed_j4(target_xyz, j4, start_q, geom_);
    if (!goal_opt) return "目標位置に到達できません（関節限界またはワークスペース外）";
    const Joint4 goal_q = *goal_opt;

    bool arm_move = false;
    for (size_t i = 0; i < 4; ++i) {
      if (std::abs(goal_q[i] - start_q[i]) > 1e-4) arm_move = true;
    }
    const bool grip_move = std::abs(gripper - start_gripper) > 5e-4;
    if (!arm_move && !grip_move) return "";

    FollowJointTrajectory::Goal arm_goal;
    if (arm_move) {
      const auto trajectory = umeonigiri_grasp::build_quintic_joint_trajectory(
          start_q, goal_q, geom_, speed, speed, 0.20, 64);
      if (trajectory.empty()) return "軌道を生成できません";
      arm_goal.trajectory.joint_names.assign(kJointNames.begin(), kJointNames.end());
      for (const TrajectoryPoint4& sample : trajectory) {
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions.assign(sample.positions.begin(), sample.positions.end());
        point.velocities.assign(sample.velocities.begin(), sample.velocities.end());
        point.accelerations.assign(sample.accelerations.begin(), sample.accelerations.end());
        point.time_from_start = ToDurationMsg(sample.time_sec);
        arm_goal.trajectory.points.push_back(std::move(point));
      }
    }
    GripperCommand::Goal grip_goal;
    grip_goal.command.position = gripper;
    grip_goal.command.max_effort = 0.0;

    ArmClient::SharedPtr arm_client;
    GripClient::SharedPtr grip_client;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      arm_client = arm_client_;
      grip_client = grip_client_;
    }
    if (arm_move && (!arm_client || !arm_client->wait_for_action_server(kServerWait))) {
      return "アームのアクションサーバーが起動していません";
    }
    if (grip_move && (!grip_client || !grip_client->wait_for_action_server(kServerWait))) {
      return "グリッパのアクションサーバーが起動していません";
    }

    uint64_t gen = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::string reason = ApplyBlockReasonLocked(std::chrono::steady_clock::now());
      if (!reason.empty()) return reason;
      if (std::abs((has_gripper_ ? gripper_m_ : 0.0) - start_gripper) > 0.02) {
        return "グリッパ状態が変化しました。再度操作してください";
      }
      for (size_t i = 0; i < 4; ++i) {
        if (std::abs(joints_[i] - start_q[i]) > 0.05) {
          return "関節フィードバックが変化しました。再度操作してください";
        }
      }
      gen = ++generation_;
      arm_active_ = arm_move;
      grip_active_ = grip_move;
      arm_handle_.reset();
      grip_handle_.reset();
      last_error_.clear();
      arm_client = arm_client_;
      grip_client = grip_client_;
    }

    auto weak = weak_from_this();
    if (arm_move) {
      auto response_promise = std::make_shared<std::promise<ArmGoalHandle::SharedPtr>>();
      auto response_future = response_promise->get_future();
      ArmClient::SendGoalOptions options;
      options.goal_response_callback =
          [weak, gen, response_promise, client = arm_client](
              ArmGoalHandle::SharedPtr goal_handle) {
            auto self = weak.lock();
            bool stale = !self;
            ArmGoalHandle::SharedPtr accepted;
            if (self) {
              std::lock_guard<std::mutex> lock(self->mutex_);
              if (gen != self->generation_) {
                stale = true;
              } else if (goal_handle) {
                self->arm_handle_ = goal_handle;
                accepted = goal_handle;
              } else {
                self->arm_active_ = false;
              }
            }
            if (stale && goal_handle && client) {
              auto future = client->async_cancel_goal(goal_handle);
              (void)future;
            }
            try {
              response_promise->set_value(accepted);
            } catch (const std::future_error&) {
            }
          };
      options.result_callback = [weak, gen](const ArmGoalHandle::WrappedResult& result) {
        auto self = weak.lock();
        if (!self) return;
        std::lock_guard<std::mutex> lock(self->mutex_);
        if (gen != self->generation_) return;
        self->arm_active_ = false;
        self->arm_handle_.reset();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED && self->last_error_.empty()) {
          self->last_error_ = "アーム動作が完了しませんでした";
        }
      };
      auto send_future = arm_client->async_send_goal(arm_goal, options);
      (void)send_future;
      if (response_future.wait_for(kGoalResponseTimeout) != std::future_status::ready) {
        AbortGeneration(gen, "アーム指令の応答がタイムアウトしました");
        return "アーム指令の応答がタイムアウトしました";
      }
      const auto goal_handle = response_future.get();
      if (!goal_handle) {
        bool stale = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          stale = (gen != generation_);
        }
        if (stale) return "";
        AbortGeneration(gen, "アーム指令が拒否されました");
        return "アーム指令が拒否されました";
      }
    }

    if (grip_move) {
      auto response_promise = std::make_shared<std::promise<GripGoalHandle::SharedPtr>>();
      auto response_future = response_promise->get_future();
      GripClient::SendGoalOptions options;
      options.goal_response_callback =
          [weak, gen, response_promise, client = grip_client](
              GripGoalHandle::SharedPtr goal_handle) {
            auto self = weak.lock();
            bool stale = !self;
            GripGoalHandle::SharedPtr accepted;
            if (self) {
              std::lock_guard<std::mutex> lock(self->mutex_);
              if (gen != self->generation_) {
                stale = true;
              } else if (goal_handle) {
                self->grip_handle_ = goal_handle;
                accepted = goal_handle;
              } else {
                self->grip_active_ = false;
              }
            }
            if (stale && goal_handle && client) {
              auto future = client->async_cancel_goal(goal_handle);
              (void)future;
            }
            try {
              response_promise->set_value(accepted);
            } catch (const std::future_error&) {
            }
          };
      options.result_callback = [weak, gen](const GripGoalHandle::WrappedResult& result) {
        auto self = weak.lock();
        if (!self) return;
        std::lock_guard<std::mutex> lock(self->mutex_);
        if (gen != self->generation_) return;
        self->grip_active_ = false;
        self->grip_handle_.reset();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED && self->last_error_.empty()) {
          self->last_error_ = "グリッパ動作が完了しませんでした";
        }
      };
      auto send_future = grip_client->async_send_goal(grip_goal, options);
      (void)send_future;
      if (response_future.wait_for(kGoalResponseTimeout) != std::future_status::ready) {
        AbortGeneration(gen, "グリッパ指令の応答がタイムアウトしました");
        return "グリッパ指令の応答がタイムアウトしました";
      }
      const auto goal_handle = response_future.get();
      if (!goal_handle) {
        bool stale = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          stale = (gen != generation_);
        }
        if (stale) return "";
        AbortGeneration(gen, "グリッパ指令が拒否されました");
        return "グリッパ指令が拒否されました";
      }
    }
    return "";
  }

  void StopImpl() {
    bool already = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      already = stopped_;
      stopped_ = true;
    }
    if (already) return;
    StopMotionImpl();
    std::lock_guard<std::mutex> lock(mutex_);
    joint_sub_.reset();
    gate_sub_.reset();
    estop_sub_.reset();
    telemetry_sub_.reset();
    arm_client_.reset();
    grip_client_.reset();
  }

  std::shared_ptr<rclcpp::Node> node_;
  ArmGeometry geom_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gate_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr telemetry_sub_;
  ArmClient::SharedPtr arm_client_;
  GripClient::SharedPtr grip_client_;

  mutable std::mutex mutex_;
  std::mutex apply_mutex_;
  bool stopped_ = false;
  bool has_joints_ = false;
  bool has_gripper_ = false;
  Joint4 joints_{};
  double gripper_m_ = 0.0;
  std::chrono::steady_clock::time_point joints_at_{};
  bool has_gate_ = false;
  bool geometry_verified_ = false;
  std::chrono::steady_clock::time_point gate_at_{};
  bool estop_active_ = false;
  bool has_telemetry_ = false;
  bool telemetry_busy_ = false;
  std::string telemetry_state_;
  std::chrono::steady_clock::time_point telemetry_at_{};
  uint64_t generation_ = 0;
  bool arm_active_ = false;
  bool grip_active_ = false;
  ArmGoalHandle::SharedPtr arm_handle_;
  GripGoalHandle::SharedPtr grip_handle_;
  std::string last_error_;
};

ManualArmController::ManualArmController(std::shared_ptr<rclcpp::Node> node)
    : impl_(std::make_shared<Impl>(std::move(node))) {
  impl_->Setup();
}

ManualArmController::~ManualArmController() {
  if (impl_) impl_->StopImpl();
}

void ManualArmController::Stop() {
  if (impl_) impl_->StopImpl();
}

nlohmann::json ManualArmController::Status() const { return impl_->StatusImpl(); }

std::string ManualArmController::Apply(const nlohmann::json& target) {
  return impl_->ApplyImpl(target);
}

std::string ManualArmController::StopMotion() { return impl_->StopMotionImpl(); }

}  // namespace umeonigiri_webnav
