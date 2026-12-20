// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/teleop_worker.hpp"

#include <algorithm>
#include <cmath>

namespace umeonigiri_webnav {
namespace {

constexpr auto kControlPeriod = std::chrono::milliseconds(50);   // 20 Hz
constexpr auto kDriveWatchdog = std::chrono::milliseconds(600);  // auto-stop if heartbeat lapses
constexpr std::uint32_t kSuspRepublishDiv = 4;                   // 5 Hz keep-alive

constexpr std::array<const char*, 4> kSuspJointNames = {
    "rocker_left_joint",
    "rocker_right_joint",
    "bogie_left_joint",
    "bogie_right_joint",
};

rclcpp::ExecutorOptions MakeExecutorOptions(const rclcpp::Node::SharedPtr& node) {
  rclcpp::ExecutorOptions opts;
  if (node) {
    opts.context = node->get_node_base_interface()->get_context();
  }
  return opts;
}

}  // namespace

TeleopWorker::TeleopWorker(NavSink* nav_sink, CommandSink* command_sink,
                           rclcpp::Node::SharedPtr shared_node)
    : nav_sink_(nav_sink),
      command_sink_(command_sink),
      node_(shared_node ? shared_node
                        : std::make_shared<rclcpp::Node>("umeonigiri_webnav_teleop")),
      owns_executor_(shared_node == nullptr),
      executor_(MakeExecutorOptions(shared_node)) {
  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  suspension_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/chassis/suspension_cmd", 10);

  joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        OnJointStates(*msg);
      });

  // Keep the 20 Hz control timer paused while idle (0 Hz wakeups); reset() resumes it on demand.
  timer_ = node_->create_wall_timer(kControlPeriod, [this] { OnTimer(); });
  timer_->cancel();
  if (owns_executor_) {
    executor_.add_node(node_);
  }
}

TeleopWorker::~TeleopWorker() { Stop(); }

void TeleopWorker::Start() {
  if (started_.exchange(true)) return;
  if (owns_executor_) {
    thread_ = std::thread([this] { executor_.spin(); });
  }
}

void TeleopWorker::Stop() {
  if (started_.exchange(false)) {
    StopDrive();
  }
  if (owns_executor_) {
    executor_.cancel();
    if (thread_.joinable()) {
      thread_.join();
    }
  }
  rclcpp::TimerBase::SharedPtr timer_to_cancel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_to_cancel = std::move(timer_);
    cmd_vel_pub_.reset();
    suspension_pub_.reset();
  }
  if (timer_to_cancel) {
    timer_to_cancel->cancel();
  }
  joint_state_sub_.reset();
}

nlohmann::json TeleopWorker::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const bool alive =
      drive_active_ &&
      (std::chrono::steady_clock::now() - last_drive_cmd_) <= kDriveWatchdog;
  return nlohmann::json{
      {"available", true},
      {"active", alive},
      {"cmd", {{"vx", alive ? cmd_vx_ : 0.0}, {"wz", alive ? cmd_wz_ : 0.0}}},
      {"limits",
       {{"max_vx", kTeleopMaxLinearMps},
        {"max_wz", kTeleopMaxAngularRadS},
        {"rocker_rad", kRockerLimitRad},
        {"bogie_rad", kBogieLimitRad}}},
      {"suspension",
       {{"mode", suspension_mode_},
        {"has_feedback", has_susp_feedback_},
        {"target",
         {{"rocker_left", target_susp_[0]},
          {"rocker_right", target_susp_[1]},
          {"bogie_left", target_susp_[2]},
          {"bogie_right", target_susp_[3]}}},
        {"actual",
         {{"rocker_left", actual_susp_[0]},
          {"rocker_right", actual_susp_[1]},
          {"bogie_left", actual_susp_[2]},
          {"bogie_right", actual_susp_[3]}}}}},
  };
}

std::string TeleopWorker::SetVelocity(double vx, double wz) {
  if (!std::isfinite(vx) || !std::isfinite(wz)) {
    return "velocity must be finite";
  }
  const double clamped_vx = std::clamp(vx, -kTeleopMaxLinearMps, kTeleopMaxLinearMps);
  const double clamped_wz = std::clamp(wz, -kTeleopMaxAngularRadS, kTeleopMaxAngularRadS);
  const bool moving = (std::abs(clamped_vx) > 1e-4) || (std::abs(clamped_wz) > 1e-4);

  bool rising_edge = false;
  bool wait_cancel_in_progress = false;
  rclcpp::TimerBase::SharedPtr timer_copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    rising_edge = moving && !drive_active_;
    cmd_vx_ = moving ? clamped_vx : 0.0;
    cmd_wz_ = moving ? clamped_wz : 0.0;
    drive_active_ = moving;
    if (rising_edge) {
      canceling_autonomy_ = true;
    } else if (canceling_autonomy_ && moving) {
      wait_cancel_in_progress = true;
    }
    last_drive_cmd_ = std::chrono::steady_clock::now();
    timer_copy = timer_;
  }

  if (wait_cancel_in_progress) {
    return "";
  }

  // Cancel active autonomy or voice commands once on drive start before publishing velocity.
  if (rising_edge) {
    if (nav_sink_ != nullptr) {
      nav_sink_->Cancel();
    }
    if (command_sink_ != nullptr) {
      command_sink_->Cancel();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    canceling_autonomy_ = false;
    if (!drive_active_) {
      return "";
    }
    last_drive_cmd_ = std::chrono::steady_clock::now();
    timer_copy = timer_;
  }

  if (moving && timer_copy && timer_copy->is_canceled()) {
    timer_copy->reset();
  }
  PublishTwist(moving ? clamped_vx : 0.0, moving ? clamped_wz : 0.0);
  return "";
}

void TeleopWorker::StopDrive() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    drive_active_ = false;
    cmd_vx_ = 0.0;
    cmd_wz_ = 0.0;
  }
  PublishTwist(0.0, 0.0);
}

std::string TeleopWorker::SetSuspension(double rocker_left, double rocker_right,
                                        double bogie_left, double bogie_right,
                                        const std::string& mode) {
  if (!std::isfinite(rocker_left) || !std::isfinite(rocker_right) ||
      !std::isfinite(bogie_left) || !std::isfinite(bogie_right)) {
    return "suspension angles must be finite";
  }
  const std::array<double, 4> clamped = {
      std::clamp(rocker_left, -kRockerLimitRad, kRockerLimitRad),
      std::clamp(rocker_right, -kRockerLimitRad, kRockerLimitRad),
      std::clamp(bogie_left, -kBogieLimitRad, kBogieLimitRad),
      std::clamp(bogie_right, -kBogieLimitRad, kBogieLimitRad),
  };
  rclcpp::TimerBase::SharedPtr timer_copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_susp_ = clamped;
    suspension_mode_ = mode;
    suspension_commanded_ = true;
    timer_copy = timer_;
  }
  if (timer_copy && timer_copy->is_canceled()) {
    timer_copy->reset();
  }
  PublishSuspension(clamped);
  return "";
}

void TeleopWorker::ResetSuspension() {
  const std::array<double, 4> zeros = {0.0, 0.0, 0.0, 0.0};
  rclcpp::TimerBase::SharedPtr timer_copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_susp_ = zeros;
    suspension_commanded_ = true;
    timer_copy = timer_;
  }
  if (timer_copy && timer_copy->is_canceled()) {
    timer_copy->reset();
  }
  PublishSuspension(zeros);
}

void TeleopWorker::OnTimer() {
  bool publish_drive = false;
  bool publish_zero_on_timeout = false;
  double vx = 0.0;
  double wz = 0.0;
  bool publish_susp = false;
  std::array<double, 4> susp_angles{};

  bool idle_now = false;
  rclcpp::TimerBase::SharedPtr timer_copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++tick_count_;
    if (drive_active_ && !canceling_autonomy_) {
      if ((std::chrono::steady_clock::now() - last_drive_cmd_) > kDriveWatchdog) {
        drive_active_ = false;
        cmd_vx_ = 0.0;
        cmd_wz_ = 0.0;
        publish_zero_on_timeout = true;
      } else {
        publish_drive = true;
        vx = cmd_vx_;
        wz = cmd_wz_;
      }
    }
    if (suspension_commanded_ && (tick_count_ % kSuspRepublishDiv == 0)) {
      publish_susp = true;
      susp_angles = target_susp_;
    }
    idle_now = !drive_active_ && !suspension_commanded_;
    if (idle_now) {
      timer_copy = timer_;
    }
  }

  if (publish_drive) {
    PublishTwist(vx, wz);
  } else if (publish_zero_on_timeout) {
    PublishTwist(0.0, 0.0);
  }
  if (publish_susp) {
    PublishSuspension(susp_angles);
  }
  if (idle_now && timer_copy) {
    timer_copy->cancel();
  }
}

void TeleopWorker::OnJointStates(const sensor_msgs::msg::JointState& msg) {
  const std::size_t n = std::min(msg.name.size(), msg.position.size());
  std::array<double, 4> parsed{};
  std::array<bool, 4> found{};
  bool any = false;
  for (std::size_t k = 0; k < n; ++k) {
    for (std::size_t i = 0; i < kSuspJointNames.size(); ++i) {
      if (msg.name[k] == kSuspJointNames[i] && std::isfinite(msg.position[k])) {
        parsed[i] = msg.position[k];
        found[i] = true;
        any = true;
      }
    }
  }
  if (!any) return;
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < kSuspJointNames.size(); ++i) {
    if (found[i]) actual_susp_[i] = parsed[i];
  }
  has_susp_feedback_ = true;
}

void TeleopWorker::PublishTwist(double vx, double wz) {
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pub = cmd_vel_pub_;
  }
  if (!pub || !rclcpp::ok()) return;
  geometry_msgs::msg::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  pub->publish(msg);
}

void TeleopWorker::PublishSuspension(const std::array<double, 4>& angles) {
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pub = suspension_pub_;
  }
  if (!pub || !rclcpp::ok()) return;
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = node_->now();
  msg.name.assign(kSuspJointNames.begin(), kSuspJointNames.end());
  msg.position.assign(angles.begin(), angles.end());
  pub->publish(msg);
}

}  // namespace umeonigiri_webnav
