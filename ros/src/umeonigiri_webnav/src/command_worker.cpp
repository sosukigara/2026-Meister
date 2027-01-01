// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/command_worker.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

namespace umeonigiri_webnav {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
// Server-side safety ceilings mirror NLU config bounds as defense in depth.
constexpr double kMaxDistanceM = 10.0;
constexpr double kMaxTurnDeg = 360.0;
constexpr double kMaxWaitSec = 30.0;
constexpr double kMinWaitSec = 0.1;
constexpr double kMaxWaypointCoordM = 1000.0;
constexpr std::size_t kMaxSequenceSteps = 64;
constexpr double kNavTimeoutSec = 180.0;
constexpr double kLinearTolM = 0.02;
constexpr double kAngleTolRad = 2.0 * kDegToRad;
constexpr double kHeadingHoldKp = 1.6;
// ★要確認★ Real chassis geometry + FOC speed limit: lidar is at x=-0.058 m, front bumper
// +0.394 m -> 0.50 m forward corridor; turning needs ~0.55 m clearance around the footprint.
constexpr double kScanStopDistanceM = 0.50;
constexpr double kScanTurnClearanceM = 0.55;
constexpr double kScanHalfAngleRad = 30.0 * kDegToRad;
constexpr auto kScanMaxAge = std::chrono::milliseconds(1500);
constexpr double kDefaultMaxLinearVel = 0.17;   // 6.0 motor rps / 20:1 / phi180 mm (FOC limit)
constexpr double kDefaultMaxAngularVel = 0.45;  // matches real_nav2_params max_angular_vel
constexpr auto kControlPeriod = std::chrono::milliseconds(50);
constexpr auto kOdomMaxAge = std::chrono::milliseconds(1500);
constexpr double kMinTimeoutSec = 5.0;

std::string FormatMeters(double m) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2) << std::abs(m) << "m";
  return os.str();
}

std::string FormatDegrees(double deg) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(0) << std::abs(deg) << "°";
  return os.str();
}

double ClampFinite(double v, double lo, double hi) {
  if (!std::isfinite(v)) return 0.0;
  return std::clamp(v, lo, hi);
}

std::string ExtractSpeed(const nlohmann::json& cmd) {
  if (cmd.contains("speed") && cmd["speed"].is_string()) {
    const std::string s = cmd["speed"].get<std::string>();
    if (s == "slow" || s == "fast") return s;
  }
  return "normal";
}

std::string ParseSingleCommandObject(const nlohmann::json& cmd,
                                     std::vector<MotionStep>* steps,
                                     bool* is_stop) {
  if (!cmd.is_object() || !cmd.contains("action") || !cmd["action"].is_string()) {
    return "command.action (string) is required";
  }
  const std::string action = cmd["action"].get<std::string>();
  if (action == "emergency_stop" || action == "stop") {
    *is_stop = true;
    return "";
  }
  if (action == "grasp") {
    steps->push_back(MotionStep{MotionStep::Kind::kGrasp, 0.0, "normal", "自動把持"});
    return "";
  }
  if (action == "release" || action == "place") {
    steps->push_back(MotionStep{
        MotionStep::Kind::kUnsupportedWork, 0.0, "normal",
        action == "release" ? "グリッパー開放" : "配置"});
    return "";
  }
  if (action == "wait") {
    const double raw_sec =
        (cmd.contains("duration_s") && cmd["duration_s"].is_number())
            ? cmd["duration_s"].get<double>()
            : 3.0;
    if (!std::isfinite(raw_sec) || raw_sec <= 0.0) {
      return "wait command requires positive duration_s";
    }
    const double sec = std::clamp(raw_sec, kMinWaitSec, kMaxWaitSec);
    std::ostringstream os;
    os << "待機 " << std::fixed << std::setprecision(1) << sec << "秒";
    steps->push_back(MotionStep{MotionStep::Kind::kWait, sec, "normal", os.str()});
    return "";
  }
  if (action == "goto_waypoint" || action == "navigate") {
    if (!cmd.contains("x") || !cmd["x"].is_number() ||
        !cmd.contains("y") || !cmd["y"].is_number()) {
      return "goto_waypoint requires numeric x and y";
    }
    const double x = cmd["x"].get<double>();
    const double y = cmd["y"].get<double>();
    if (!std::isfinite(x) || !std::isfinite(y) ||
        std::abs(x) > kMaxWaypointCoordM || std::abs(y) > kMaxWaypointCoordM) {
      return "goto_waypoint coordinates out of range";
    }
    double yaw = 0.0;
    if (cmd.contains("yaw_rad") && cmd["yaw_rad"].is_number()) {
      const double raw_yaw = cmd["yaw_rad"].get<double>();
      if (!std::isfinite(raw_yaw)) {
        return "goto_waypoint yaw_rad must be finite";
      }
      yaw = NormalizeAngleRad(raw_yaw);
    } else if (cmd.contains("yaw_deg") && cmd["yaw_deg"].is_number()) {
      const double raw_deg = cmd["yaw_deg"].get<double>();
      if (!std::isfinite(raw_deg)) {
        return "goto_waypoint yaw_deg must be finite";
      }
      yaw = NormalizeAngleRad(raw_deg * kDegToRad);
    }
    const std::string place =
        (cmd.contains("label") && cmd["label"].is_string() && !cmd["label"].get<std::string>().empty())
            ? cmd["label"].get<std::string>()
            : "指定地点";
    MotionStep step;
    step.kind = MotionStep::Kind::kNavigate;
    step.label = place + "へ移動";
    step.x = x;
    step.y = y;
    step.yaw = yaw;
    steps->push_back(std::move(step));
    return "";
  }
  if (action != "move") {
    return "unsupported command action: " + action;
  }

  const std::string speed = ExtractSpeed(cmd);
  const std::string direction =
      (cmd.contains("direction") && cmd["direction"].is_string())
          ? cmd["direction"].get<std::string>()
          : "";

  const double linear_x =
      (cmd.contains("linear_x_m") && cmd["linear_x_m"].is_number())
          ? ClampFinite(cmd["linear_x_m"].get<double>(), -kMaxDistanceM, kMaxDistanceM)
          : 0.0;
  const double linear_y =
      (cmd.contains("linear_y_m") && cmd["linear_y_m"].is_number())
          ? ClampFinite(cmd["linear_y_m"].get<double>(), -kMaxDistanceM, kMaxDistanceM)
          : 0.0;
  const double angular_z_deg =
      (cmd.contains("angular_z_deg") && cmd["angular_z_deg"].is_number())
          ? ClampFinite(cmd["angular_z_deg"].get<double>(), -kMaxTurnDeg, kMaxTurnDeg)
          : 0.0;

  // 6W 4WS chassis cannot strafe laterally; decompose into turn +/-90 -> drive -> turn back.
  if (std::abs(linear_y) > 1e-4 && std::abs(linear_x) <= 1e-4 &&
      std::abs(angular_z_deg) <= 1e-4) {
    const double turn_sign = linear_y > 0.0 ? 1.0 : -1.0;
    const std::string dir_label = linear_y > 0.0 ? "左横移動 " : "右横移動 ";
    steps->push_back(MotionStep{MotionStep::Kind::kTurn, turn_sign * 90.0 * kDegToRad, speed,
                                dir_label + "(旋回)"});
    steps->push_back(MotionStep{MotionStep::Kind::kLinear, std::abs(linear_y), speed,
                                dir_label + FormatMeters(linear_y)});
    steps->push_back(MotionStep{MotionStep::Kind::kTurn, -turn_sign * 90.0 * kDegToRad, speed,
                                dir_label + "(姿勢復帰)"});
    return "";
  }

  bool added = false;
  if (std::abs(angular_z_deg) > 1e-3) {
    const std::string label =
        (direction == "turn_around")
            ? ("反転 " + FormatDegrees(angular_z_deg))
            : ((angular_z_deg > 0.0 ? "左旋回 " : "右旋回 ") + FormatDegrees(angular_z_deg));
    steps->push_back(MotionStep{MotionStep::Kind::kTurn, angular_z_deg * kDegToRad, speed, label});
    added = true;
    // Some turn commands also specify a forward travel distance (e.g. "右に曲がって1m進んで").
    // Ignore distance_m when linear_x_m is already provided (e.g. diagonal moves) to prevent double travel.
    if (std::abs(linear_x) <= 1e-4 &&
        cmd.contains("distance_m") && cmd["distance_m"].is_number()) {
      const double dist = ClampFinite(cmd["distance_m"].get<double>(), 0.0, kMaxDistanceM);
      if (dist > 1e-4) {
        steps->push_back(
            MotionStep{MotionStep::Kind::kLinear, dist, speed, "前進 " + FormatMeters(dist)});
      }
    }
  }
  if (std::abs(linear_x) > 1e-4) {
    const std::string label =
        (linear_x > 0.0 ? "前進 " : "後退 ") + FormatMeters(linear_x);
    steps->push_back(MotionStep{MotionStep::Kind::kLinear, linear_x, speed, label});
    added = true;
  }
  if (!added) {
    return "move command has zero displacement";
  }
  return "";
}

}  // namespace

double NormalizeAngleRad(double rad) {
  if (!std::isfinite(rad)) return 0.0;
  double out = std::remainder(rad, 2.0 * kPi);
  if (out == -kPi) out = kPi;
  return out;
}

std::string ParseCommandPayload(const nlohmann::json& payload, std::vector<MotionStep>* steps,
                                bool* is_stop) {
  if (steps == nullptr || is_stop == nullptr) {
    return "internal null output";
  }
  steps->clear();
  *is_stop = false;

  if (!payload.is_object()) {
    return "payload must be a JSON object";
  }
  const std::string intent =
      (payload.contains("intent") && payload["intent"].is_string())
          ? payload["intent"].get<std::string>()
          : "";

  if (intent == "stop") {
    *is_stop = true;
    return "";
  }
  if (intent == "unknown") {
    return "認識できない指令です (intent=unknown)";
  }

  if (intent == "sequence") {
    const nlohmann::json* list = nullptr;
    if (payload.contains("commands") && payload["commands"].is_array()) {
      list = &payload["commands"];
    } else if (payload.contains("command") && payload["command"].is_object() &&
               payload["command"].contains("steps") && payload["command"]["steps"].is_array()) {
      list = &payload["command"]["steps"];
    }
    if (list == nullptr || list->empty()) {
      return "sequence command requires non-empty steps";
    }
    if (list->size() > kMaxSequenceSteps) {
      return "sequence command has too many steps";
    }
    for (const auto& item : *list) {
      bool step_stop = false;
      const std::string err = ParseSingleCommandObject(item, steps, &step_stop);
      if (!err.empty()) return err;
      if (step_stop) {
        steps->clear();
        *is_stop = true;
        return "";
      }
    }
    return steps->empty() ? "sequence produced no executable steps" : "";
  }

  if (payload.contains("command") && payload["command"].is_object()) {
    return ParseSingleCommandObject(payload["command"], steps, is_stop);
  }
  // Also accept a bare command object with "action" directly.
  if (payload.contains("action") && payload["action"].is_string()) {
    return ParseSingleCommandObject(payload, steps, is_stop);
  }
  return "command object is required";
}

double ComputeLinearSpeed(double remaining_m, const std::string& speed, bool backward,
                          double max_linear_mps) {
  // Ceiling comes from the real FOC wheel limit (0.17 m/s = 6.0 motor rps / 20 / phi180mm).
  const double base = (std::isfinite(max_linear_mps) && max_linear_mps > 0.0)
                          ? max_linear_mps
                          : kDefaultMaxLinearVel;
  double max_v = base * 0.75;
  if (speed == "slow") {
    max_v = base * 0.45;
  } else if (speed == "fast") {
    max_v = base;
  }
  if (backward) {
    max_v *= 0.75;
  }
  constexpr double kMinV = 0.05;
  constexpr double kRampKp = 1.2;
  const double mag = std::clamp(std::abs(remaining_m) * kRampKp, kMinV, max_v);
  return backward ? -mag : mag;
}

double ComputeAngularSpeed(double remaining_rad, const std::string& speed,
                           double max_angular_rad_s) {
  const double base = (std::isfinite(max_angular_rad_s) && max_angular_rad_s > 0.0)
                          ? max_angular_rad_s
                          : kDefaultMaxAngularVel;
  double max_w = base * 0.75;
  if (speed == "slow") {
    max_w = base * 0.50;
  } else if (speed == "fast") {
    max_w = base;
  }
  constexpr double kMinW = 0.15;
  constexpr double kRampKp = 2.4;
  const double mag = std::clamp(std::abs(remaining_rad) * kRampKp, kMinW, max_w);
  return remaining_rad >= 0.0 ? mag : -mag;
}

namespace {

rclcpp::ExecutorOptions MakeExecutorOptions(const rclcpp::Node::SharedPtr& node) {
  rclcpp::ExecutorOptions opts;
  if (node) {
    opts.context = node->get_node_base_interface()->get_context();
  }
  return opts;
}

}  // namespace

CommandWorker::CommandWorker(
    NavSink* nav_sink, ArmSink* arm_sink, rclcpp::Node::SharedPtr shared_node,
    const MapListener* map_listener,
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr shared_cmd_vel_pub)
    : nav_sink_(nav_sink),
      arm_sink_(arm_sink),
      map_listener_(map_listener),
      node_(shared_node ? shared_node
                        : std::make_shared<rclcpp::Node>("umeonigiri_webnav_command")),
      owns_executor_(shared_node == nullptr) {
  const double raw_max_linear = node_->declare_parameter<double>(
      "command_max_linear_vel", kDefaultMaxLinearVel);
  const double raw_max_angular = node_->declare_parameter<double>(
      "command_max_angular_vel", kDefaultMaxAngularVel);
  max_linear_vel_ = (std::isfinite(raw_max_linear) && raw_max_linear > 0.0)
                        ? raw_max_linear
                        : kDefaultMaxLinearVel;
  max_angular_vel_ = (std::isfinite(raw_max_angular) && raw_max_angular > 0.0)
                         ? raw_max_angular
                         : kDefaultMaxAngularVel;
  cmd_vel_pub_ = shared_cmd_vel_pub
                     ? std::move(shared_cmd_vel_pub)
                     : node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { OnScan(msg); });
  // Subscribe to /odom only when no shared MapListener cache is injected (standalone / test mode).
  if (map_listener_ == nullptr) {
    fallback_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(20),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          const auto& p = msg->pose.pose.position;
          const auto& q = msg->pose.pose.orientation;
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(q.x) ||
              !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) {
            return;
          }
          const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          if (!std::isfinite(yaw)) return;
          std::lock_guard<std::mutex> lock(fallback_odom_lock_);
          fallback_odom_pose_ = OdomPose{p.x, p.y, yaw, std::chrono::steady_clock::now()};
        });
  }
  if (owns_executor_) {
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(
        MakeExecutorOptions(node_));
    executor_->add_node(node_);
  }
}

CommandWorker::~CommandWorker() { Stop(); }

void CommandWorker::Start() {
  if (started_.exchange(true)) return;
  stop_requested_.store(false);
  if (owns_executor_ && executor_) {
    ros_thread_ = std::thread([this] { executor_->spin(); });
  }
  worker_thread_ = std::thread([this] { RunMotionLoop(); });
}

void CommandWorker::Stop() {
  started_.store(false);
  stop_requested_.store(true);
  canceled_up_to_.store(job_seq_.load());
  wakeup_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  if (owns_executor_ && executor_) {
    executor_->cancel();
    if (ros_thread_.joinable()) {
      ros_thread_.join();
    }
    executor_.reset();
  }
  {
    std::lock_guard<std::mutex> lock(lock_);
    cmd_vel_pub_.reset();
    fallback_odom_sub_.reset();
    scan_sub_.reset();
  }
}

nlohmann::json CommandWorker::Status() const {
  std::lock_guard<std::mutex> lock(lock_);
  return status_;
}

bool CommandWorker::IsCanceled(std::uint64_t job_id) const {
  return stop_requested_.load() || canceled_up_to_.load() >= job_id;
}

void CommandWorker::SetStatus(const nlohmann::json& patch) {
  std::lock_guard<std::mutex> lock(lock_);
  status_.update(patch);
}

void CommandWorker::SetJobStatus(std::uint64_t job_id, const nlohmann::json& patch) {
  std::lock_guard<std::mutex> lock(lock_);
  if (job_seq_.load() != job_id || IsCanceled(job_id)) {
    return;
  }
  status_.update(patch);
}

std::string CommandWorker::Execute(const nlohmann::json& payload) {
  std::vector<MotionStep> steps;
  bool is_stop = false;
  const std::string err = ParseCommandPayload(payload, &steps, &is_stop);
  if (!err.empty()) {
    return err;
  }

  std::string raw_text =
      (payload.contains("raw_text") && payload["raw_text"].is_string())
          ? payload["raw_text"].get<std::string>()
          : "";
  if (raw_text.size() > 512) {
    raw_text.resize(512);
  }
  const std::string intent =
      (payload.contains("intent") && payload["intent"].is_string())
          ? payload["intent"].get<std::string>()
          : (is_stop ? "stop" : "move");
  const std::string nlu_tier =
      (payload.contains("nlu_tier") && payload["nlu_tier"].is_string())
          ? payload["nlu_tier"].get<std::string>()
          : "";
  const double raw_confidence =
      (payload.contains("confidence") && payload["confidence"].is_number())
          ? payload["confidence"].get<double>()
          : 0.0;
  const double confidence =
      std::isfinite(raw_confidence) ? std::clamp(raw_confidence, 0.0, 1.0) : 0.0;

  if (is_stop) {
    {
      std::lock_guard<std::mutex> lock(lock_);
      const std::uint64_t id = job_seq_.fetch_add(1) + 1;
      canceled_up_to_.store(id);
      queue_.clear();
      status_.update({
          {"state", "stopped"},
          {"message", "緊急停止しました"},
          {"raw_text", raw_text},
          {"intent", "stop"},
          {"nlu_tier", nlu_tier},
          {"step_index", 0},
          {"step_count", 0},
          {"current_action", "緊急停止"},
          {"progress", 0.0},
      });
    }
    if (EstopSink* estop = estop_sink_.load(std::memory_order_acquire); estop != nullptr) {
      const std::string estop_err = estop->Engage();
      if (!estop_err.empty()) {
        std::lock_guard<std::mutex> lock(lock_);
        status_["message"] = "緊急停止しました（E-STOP 送信済み、FOC 応答なし）";
      }
    } else if (nav_sink_ != nullptr) {
      nav_sink_->Cancel();
    }
    PublishZeroBurst();
    return "";
  }

  if (nav_sink_ != nullptr) {
    nav_sink_->Cancel();
  }
  {
    std::lock_guard<std::mutex> lock(lock_);
    const std::uint64_t id = job_seq_.fetch_add(1) + 1;
    // Preempt any earlier in-flight job without canceling this newly queued job.
    canceled_up_to_.store(id - 1);
    Job job{id, raw_text, intent, nlu_tier, confidence, std::move(steps)};
    queue_.clear();
    status_.update({
        {"state", "running"},
        {"message", "指令を受け付けました"},
        {"raw_text", job.raw_text},
        {"intent", job.intent},
        {"nlu_tier", job.nlu_tier},
        {"step_index", 0},
        {"step_count", static_cast<int>(job.steps.size())},
        {"current_action", job.steps.front().label},
        {"progress", 0.0},
    });
    queue_.push_back(std::move(job));
  }
  wakeup_.notify_one();
  return "";
}

void CommandWorker::Cancel() {
  bool was_active = false;
  {
    std::lock_guard<std::mutex> lock(lock_);
    canceled_up_to_.store(job_seq_.load());
    was_active = running_ || !queue_.empty() || status_.value("state", "") == "running";
    queue_.clear();
    if (was_active) {
      status_.update({
          {"state", "canceled"},
          {"message", "指令を停止しました"},
          {"current_action", ""},
      });
    }
  }
  if (nav_sink_ != nullptr) {
    nav_sink_->Cancel();
  }
  if (was_active) {
    PublishZeroBurst();
  }
}

void CommandWorker::OnScan(const sensor_msgs::msg::LaserScan::SharedPtr& msg) {
  if (!msg || msg->ranges.empty() || !std::isfinite(msg->angle_min) ||
      !std::isfinite(msg->angle_increment) || msg->ranges.size() > 100000) {
    return;
  }
  std::lock_guard<std::mutex> lock(scan_lock_);
  scan_ranges_ = msg->ranges;
  scan_angle_min_ = msg->angle_min;
  scan_angle_increment_ = msg->angle_increment;
  scan_stamp_ = std::chrono::steady_clock::now();
  has_scan_ = true;
}

std::string CommandWorker::CheckScanGate(bool backward, bool turning) const {
  std::lock_guard<std::mutex> lock(scan_lock_);
  if (!has_scan_ || std::chrono::steady_clock::now() - scan_stamp_ > kScanMaxAge) {
    return "LiDAR /scan が未受信または古いため移動を停止しました";
  }
  const double cos_half = std::cos(kScanHalfAngleRad);
  const double required = turning ? kScanTurnClearanceM : kScanStopDistanceM;
  for (std::size_t i = 0; i < scan_ranges_.size(); ++i) {
    const float r = scan_ranges_[i];
    if (!std::isfinite(r) || r <= 0.0f) {
      continue;
    }
    if (turning) {
      if (static_cast<double>(r) < required) {
        return "LiDAR 周囲の障害物により旋回を中止しました";
      }
      continue;
    }
    const double angle = static_cast<double>(scan_angle_min_) +
                         static_cast<double>(i) * static_cast<double>(scan_angle_increment_);
    const double c = std::cos(angle);
    const bool in_sector = backward ? (c <= -cos_half) : (c >= cos_half);
    if (in_sector && static_cast<double>(r) < required) {
      return backward ? "LiDAR 後方の障害物により停止しました"
                      : "LiDAR 前方の障害物により停止しました";
    }
  }
  return "";
}

void CommandWorker::PublishTwist(double vx, double wz) {
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
  {
    std::lock_guard<std::mutex> lock(lock_);
    pub = cmd_vel_pub_;
  }
  if (!pub || !rclcpp::ok()) return;
  geometry_msgs::msg::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  pub->publish(msg);
}

void CommandWorker::PublishZeroBurst() {
  for (int i = 0; i < 3; ++i) {
    PublishTwist(0.0, 0.0);
    if (i < 2) {
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
  }
}

std::optional<OdomPose> CommandWorker::LatestOdom(
    std::chrono::milliseconds max_age) const {
  if (map_listener_ != nullptr) {
    return map_listener_->LatestOdomPose(max_age);
  }
  std::lock_guard<std::mutex> lock(fallback_odom_lock_);
  if (!fallback_odom_pose_.has_value()) {
    return std::nullopt;
  }
  if (std::chrono::steady_clock::now() - fallback_odom_pose_->stamp > max_age) {
    return std::nullopt;
  }
  return fallback_odom_pose_;
}

void CommandWorker::RunMotionLoop() {
  while (!stop_requested_.load()) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(lock_);
      wakeup_.wait(lock, [this] { return stop_requested_.load() || !queue_.empty(); });
      if (stop_requested_.load()) return;
      job = std::move(queue_.front());
      queue_.pop_front();
      running_ = true;
    }
    if (!IsCanceled(job.id)) {
      ExecuteJob(job);
    }
    {
      std::lock_guard<std::mutex> lock(lock_);
      running_ = false;
    }
  }
}

void CommandWorker::ExecuteJob(const Job& job) {
  const std::size_t total = job.steps.size();
  for (std::size_t i = 0; i < total; ++i) {
    if (IsCanceled(job.id)) {
      PublishZeroBurst();
      return;
    }
    const MotionStep& step = job.steps[i];
    SetJobStatus(job.id, {
        {"state", "running"},
        {"step_index", static_cast<int>(i)},
        {"step_count", static_cast<int>(total)},
        {"current_action", step.label},
        {"message", step.label + " を実行中..."},
    });

    std::string err;
    switch (step.kind) {
      case MotionStep::Kind::kLinear:
        err = ExecuteLinearStep(step, job.id, i, total);
        break;
      case MotionStep::Kind::kTurn:
        err = ExecuteTurnStep(step, job.id, i, total);
        break;
      case MotionStep::Kind::kGrasp:
        err = ExecuteGraspStep();
        break;
      case MotionStep::Kind::kWait:
        err = ExecuteWaitStep(step, job.id, i, total);
        break;
      case MotionStep::Kind::kNavigate:
        err = ExecuteNavigateStep(step, job.id, i, total);
        break;
      case MotionStep::Kind::kUnsupportedWork:
        err = step.label + " は現在のアームサービスで未対応です（把持のみ対応）";
        break;
    }

    if (IsCanceled(job.id)) {
      PublishZeroBurst();
      return;
    }
    if (!err.empty()) {
      PublishZeroBurst();
      SetJobStatus(job.id, {
          {"state", "failed"},
          {"message", err},
          {"current_action", step.label},
      });
      return;
    }
  }

  PublishZeroBurst();
  SetJobStatus(job.id, {
      {"state", "succeeded"},
      {"step_index", static_cast<int>(total)},
      {"step_count", static_cast<int>(total)},
      {"current_action", ""},
      {"progress", 1.0},
      {"message", "指令が完了しました"},
  });
}

std::string CommandWorker::ExecuteLinearStep(const MotionStep& step, std::uint64_t job_id,
                                             std::size_t step_idx, std::size_t total_steps) {
  const auto start_pose = LatestOdom(kOdomMaxAge);
  if (!start_pose) {
    return "オドメトリ (/odom) が未受信のため移動できません";
  }

  const double target_dist = std::abs(step.value);
  const bool backward = step.value < 0.0;
  const double dir_sign = backward ? -1.0 : 1.0;
  const double cos_yaw = std::cos(start_pose->yaw);
  const double sin_yaw = std::sin(start_pose->yaw);
  const double nominal_v =
      std::abs(ComputeLinearSpeed(target_dist, step.speed, backward, max_linear_vel_));
  const double timeout_s = std::max(kMinTimeoutSec, (target_dist / std::max(0.08, nominal_v)) * 2.5 + 3.0);
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<std::int64_t>(timeout_s * 1000.0));

  while (rclcpp::ok() && !IsCanceled(job_id)) {
    const auto cur = LatestOdom(kOdomMaxAge);
    if (!cur) {
      PublishZeroBurst();
      return "移動中にオドメトリ (/odom) が途絶えました";
    }
    const double dx = cur->x - start_pose->x;
    const double dy = cur->y - start_pose->y;
    const double traveled = dir_sign * (dx * cos_yaw + dy * sin_yaw);
    const double remaining = target_dist - traveled;

    const double step_prog = std::clamp(traveled / std::max(1e-4, target_dist), 0.0, 1.0);
    const double overall = (static_cast<double>(step_idx) + step_prog) /
                           static_cast<double>(std::max<std::size_t>(1, total_steps));
    SetJobStatus(job_id, {{"progress", overall}});

    if (remaining <= kLinearTolM) {
      PublishZeroBurst();
      return "";
    }
    if (std::chrono::steady_clock::now() > deadline) {
      PublishZeroBurst();
      return step.label + " がタイムアウトしました";
    }

    const std::string scan_err = CheckScanGate(backward, false);
    if (!scan_err.empty()) {
      PublishZeroBurst();
      return scan_err;
    }
    const double vx = ComputeLinearSpeed(remaining, step.speed, backward, max_linear_vel_);
    const double yaw_err = NormalizeAngleRad(start_pose->yaw - cur->yaw);
    const double max_hold_wz = std::min(0.5, max_angular_vel_);
    const double wz = std::clamp(kHeadingHoldKp * yaw_err, -max_hold_wz, max_hold_wz);
    PublishTwist(vx, wz);
    std::this_thread::sleep_for(kControlPeriod);
  }
  PublishZeroBurst();
  return "";
}

std::string CommandWorker::ExecuteTurnStep(const MotionStep& step, std::uint64_t job_id,
                                           std::size_t step_idx, std::size_t total_steps) {
  const auto start_pose = LatestOdom(kOdomMaxAge);
  if (!start_pose) {
    return "オドメトリ (/odom) が未受信のため旋回できません";
  }

  const double target_rad = step.value;
  const double target_abs = std::abs(target_rad);
  const double nominal_w =
      std::abs(ComputeAngularSpeed(target_rad, step.speed, max_angular_vel_));
  const double timeout_s = std::max(kMinTimeoutSec, (target_abs / std::max(0.2, nominal_w)) * 2.5 + 3.0);
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<std::int64_t>(timeout_s * 1000.0));

  double prev_yaw = start_pose->yaw;
  double accum_yaw = 0.0;

  while (rclcpp::ok() && !IsCanceled(job_id)) {
    const auto cur = LatestOdom(kOdomMaxAge);
    if (!cur) {
      PublishZeroBurst();
      return "旋回中にオドメトリ (/odom) が途絶えました";
    }
    const double dyaw = NormalizeAngleRad(cur->yaw - prev_yaw);
    prev_yaw = cur->yaw;
    accum_yaw += dyaw;

    const double remaining = target_rad - accum_yaw;
    const double signed_progress =
        (target_rad >= 0.0 ? accum_yaw : -accum_yaw) / std::max(1e-4, target_abs);
    const double step_prog = std::clamp(signed_progress, 0.0, 1.0);
    const double overall = (static_cast<double>(step_idx) + step_prog) /
                           static_cast<double>(std::max<std::size_t>(1, total_steps));
    SetJobStatus(job_id, {{"progress", overall}});

    if (std::abs(remaining) <= kAngleTolRad ||
        (target_rad > 0.0 && remaining <= 0.0) ||
        (target_rad < 0.0 && remaining >= 0.0)) {
      PublishZeroBurst();
      return "";
    }
    if (std::chrono::steady_clock::now() > deadline) {
      PublishZeroBurst();
      return step.label + " がタイムアウトしました";
    }

    const std::string scan_err = CheckScanGate(false, true);
    if (!scan_err.empty()) {
      PublishZeroBurst();
      return scan_err;
    }
    const double wz = ComputeAngularSpeed(remaining, step.speed, max_angular_vel_);
    PublishTwist(0.0, wz);
    std::this_thread::sleep_for(kControlPeriod);
  }
  PublishZeroBurst();
  return "";
}

std::string CommandWorker::ExecuteWaitStep(const MotionStep& step, std::uint64_t job_id,
                                           std::size_t step_idx, std::size_t total_steps) {
  PublishZeroBurst();
  const double total_s = std::clamp(step.value, kMinWaitSec, kMaxWaitSec);
  const auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !IsCanceled(job_id)) {
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const double step_prog = std::clamp(elapsed / total_s, 0.0, 1.0);
    const double overall = (static_cast<double>(step_idx) + step_prog) /
                           static_cast<double>(std::max<std::size_t>(1, total_steps));
    SetJobStatus(job_id, {{"progress", overall}});
    if (elapsed >= total_s) return "";
    std::this_thread::sleep_for(kControlPeriod);
  }
  return "";
}

std::string CommandWorker::ExecuteNavigateStep(const MotionStep& step, std::uint64_t job_id,
                                               std::size_t step_idx, std::size_t total_steps) {
  if (nav_sink_ == nullptr) {
    return "自律移動機能 (Nav2) が利用できません";
  }
  PublishZeroBurst();
  if (IsCanceled(job_id) || !rclcpp::ok()) {
    return "";
  }
  const std::uint64_t prev_tour_id = nav_sink_->Status().value("tour_id", std::uint64_t{0});
  nav_sink_->Submit({Waypoint{step.x, step.y, step.yaw, true}});
  const auto start = std::chrono::steady_clock::now();
  bool saw_active = false;
  while (rclcpp::ok() && !IsCanceled(job_id)) {
    const nlohmann::json nav_st = nav_sink_->Status();
    const std::string state = nav_st.value("state", "idle");
    const std::uint64_t cur_tour_id = nav_st.value("tour_id", std::uint64_t{0});
    const bool is_our_tour = (cur_tour_id > prev_tour_id) ||
                             (cur_tour_id == 0 && (state == "queued" || state == "sending" || state == "navigating"));
    if (is_our_tour && (state == "queued" || state == "sending" || state == "navigating")) {
      saw_active = true;
      const double overall = (static_cast<double>(step_idx) + 0.5) /
                             static_cast<double>(std::max<std::size_t>(1, total_steps));
      SetJobStatus(job_id, {{"progress", overall}});
    } else if (saw_active || cur_tour_id > prev_tour_id) {
      if (state == "succeeded") {
        return "";
      } else if (state == "failed") {
        return nav_st.value("message", "自律移動に失敗しました");
      } else if (state == "canceled") {
        return "自律移動がキャンセルされました";
      } else if (saw_active && state == "idle") {
        return "";
      }
    }
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (elapsed > kNavTimeoutSec) {
      nav_sink_->Cancel();
      return step.label + " がタイムアウトしました";
    }
    if (!saw_active && elapsed > 2.0) {
      nav_sink_->Cancel();
      return step.label + " を開始できませんでした (タイムアウト)";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (IsCanceled(job_id)) {
    nav_sink_->Cancel();
  }
  return "";
}

std::string CommandWorker::ExecuteGraspStep() {
  if (arm_sink_ == nullptr) {
    return "アーム制御機能が利用できません";
  }
  PublishZeroBurst();
  return arm_sink_->Trigger();
}

}  // namespace umeonigiri_webnav
