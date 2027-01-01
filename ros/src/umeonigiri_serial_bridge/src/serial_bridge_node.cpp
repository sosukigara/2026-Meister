#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int16_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

#include "umeonigiri_serial_bridge/uptime.hpp"
#include "umeonigiri_serial_bridge/estop_clear_sync.hpp"
#include "umeonigiri_serial_bridge/ackermann_imu_odometry.hpp"
#include "umeonigiri_serial_bridge/bridge_core.hpp"
#include "umeonigiri_serial_bridge/feedback_publisher.hpp"
#include "umeonigiri_serial_bridge/frames.hpp"
#include "umeonigiri_serial_bridge/odometry_publisher.hpp"

namespace umeonigiri_serial_bridge {

/// Must match node name in serial_bridge.launch.py and real_robot.launch.py.
constexpr char kNodeName[] = "umeonigiri_serial_bridge";

namespace {

double NowSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

uint32_t UptimeMilliseconds() {
  using Clock = std::chrono::steady_clock;
  using Milliseconds = std::chrono::milliseconds;
  return MillisecondsToUptime(static_cast<uint64_t>(
      std::chrono::duration_cast<Milliseconds>(Clock::now().time_since_epoch()).count()));
}

/// RX poll wait [ms]; non-zero timeout avoids 100% CPU spin on idle UART.
constexpr int kRxTimeoutMs = 20;
/// Main-board feedback silence longer than this latches a software E-STOP (FB_STATE is 100 Hz).
constexpr double kMainBoardFeedbackTimeoutS = 1.0;

}  // namespace

class SerialBridgeNode final : public rclcpp::Node {
 public:
  explicit SerialBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node(kNodeName, options) {
    BridgeParams params;
    params.serial_port = declare_parameter<std::string>("serial_port", kDefaultPort);
    params.baud = declare_parameter<int>("baud", kDefaultBaud);
    params.kinematics.wheelbase_m = declare_parameter<double>("wheelbase", 0.6075);
    params.kinematics.track_width_m = declare_parameter<double>("track_width", 0.3425);
    params.kinematics.use_4ws_ackermann = declare_parameter<bool>("use_4ws_ackermann", true);
    // [m/s] matches meister_robot.yaml max_linear_mm_per_sec (396 mm/s: 14 rps, 1:20, phi180mm).
    params.kinematics.max_linear_vel_mps = declare_parameter<double>("max_linear_vel", 0.396);
    params.kinematics.max_steering_deg =
        declare_parameter<double>("max_steering_deg", 30.0);
    params.kinematics.steer_invert = declare_parameter<bool>("steer_invert", false);
    steer_invert_ = params.kinematics.steer_invert;
    params.kinematics.drive_invert = declare_parameter<bool>("drive_invert", false);
    params.cmd_timeout_s = declare_parameter<double>("cmd_timeout", 0.5);

    // Fail fast at startup rather than throwing inside rclcpp::spin callback
    if (!std::isfinite(params.kinematics.wheelbase_m) || params.kinematics.wheelbase_m <= 0.0) {
      throw std::invalid_argument("wheelbase must be positive");
    }
    if (!std::isfinite(params.kinematics.track_width_m) || params.kinematics.track_width_m < 0.0) {
      throw std::invalid_argument("track_width must be non-negative");
    }
    if (!std::isfinite(params.kinematics.max_linear_vel_mps) ||
        params.kinematics.max_linear_vel_mps <= 0.0) {
      throw std::invalid_argument("max_linear_vel must be positive");
    }
    if (!std::isfinite(params.kinematics.max_steering_deg) ||
        params.kinematics.max_steering_deg <= 0.0) {
      throw std::invalid_argument("max_steering_deg must be positive");
    }
    if (!std::isfinite(params.cmd_timeout_s) || params.cmd_timeout_s <= 0.0) {
      throw std::invalid_argument("cmd_timeout must be positive");
    }
    if (params.baud <= 0) {
      throw std::invalid_argument("baud must be positive");
    }

    publish_odom_ = declare_parameter<bool>("publish_odom", true);
    publish_odom_tf_ = declare_parameter<bool>("publish_odom_tf", true);
    odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "odom");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_footprint");
    const double raw_odom_rate_hz = declare_parameter<double>("odom_rate_hz", 50.0);
    if (!std::isfinite(raw_odom_rate_hz) || raw_odom_rate_hz <= 0.0) {
      throw std::invalid_argument("odom_rate_hz must be positive");
    }
    const double odom_rate_hz = std::clamp(raw_odom_rate_hz, 1.0, 200.0);
    const double raw_idle_rate_hz = declare_parameter<double>("idle_odom_rate_hz", 20.0);
    if (!std::isfinite(raw_idle_rate_hz) || raw_idle_rate_hz < 0.0) {
      throw std::invalid_argument("idle_odom_rate_hz must be non-negative");
    }
    const double idle_odom_rate_hz = std::min(raw_idle_rate_hz, odom_rate_hz);

    OdometryConfig odom_cfg{};
    odom_cfg.wheelbase_m = params.kinematics.wheelbase_m;
    odom_cfg.track_width_m = params.kinematics.track_width_m;
    odom_cfg.max_linear_vel_mps = params.kinematics.max_linear_vel_mps;
    odom_cfg.max_steering_deg = params.kinematics.max_steering_deg;
    odom_cfg.four_wheel_steering = params.kinematics.use_4ws_ackermann;
    odom_cfg.cmd_timeout_s = params.cmd_timeout_s;
    odom_cfg.imu_yaw_fusion_gain = declare_parameter<double>("imu_yaw_fusion_gain", 0.85);
    odom_cfg.imu_use_differential_yaw =
        declare_parameter<bool>("imu_use_differential_yaw", true);
    odom_cfg.imu_wz_fusion_gain = declare_parameter<double>("imu_wz_fusion_gain", 0.70);
    odom_cfg.imu_require_gyro_calib =
        declare_parameter<bool>("imu_require_gyro_calib", false);
    odom_cfg.imu_max_jump_rad_per_s =
        declare_parameter<double>("imu_max_jump_rad_per_s", 3.5);
    odom_cfg.imu_max_innovation_rad_per_s =
        declare_parameter<double>("imu_max_innovation_rad_per_s", 1.2);
    odom_cfg.use_encoder_feedback =
        declare_parameter<bool>("use_encoder_feedback", false);
    odom_cfg.encoder_units_to_mps =
        declare_parameter<double>("encoder_units_to_mps", 0.001);
    odom_cfg.encoder_timeout_s =
        declare_parameter<double>("encoder_timeout_s", 0.25);

    if (!std::isfinite(odom_cfg.imu_yaw_fusion_gain) ||
        !std::isfinite(odom_cfg.imu_wz_fusion_gain) ||
        !std::isfinite(odom_cfg.imu_max_jump_rad_per_s) ||
        odom_cfg.imu_max_jump_rad_per_s <= 0.0 ||
        !std::isfinite(odom_cfg.imu_max_innovation_rad_per_s) ||
        odom_cfg.imu_max_innovation_rad_per_s <= 0.0 ||
        !std::isfinite(odom_cfg.encoder_units_to_mps) ||
        !std::isfinite(odom_cfg.encoder_timeout_s) ||
        odom_cfg.encoder_timeout_s <= 0.0) {
      throw std::invalid_argument("odometry parameters must be finite and valid");
    }

    odometry_ = std::make_unique<OdometryPublisher>(
        *this, odom_cfg, publish_odom_, publish_odom_tf_, odom_frame_id_, base_frame_id_,
        idle_odom_rate_hz);
    const std::string imu_topic = declare_parameter<std::string>("imu_topic", "/imu/data");
    const std::string default_ext_imu = (imu_topic != "/imu/data") ? "/imu/data" : "";
    const std::string external_imu_topic =
        declare_parameter<std::string>("external_imu_topic", default_ext_imu);
    external_imu_enabled_ = !external_imu_topic.empty();
    const std::string cmd_vel_eff_topic =
        declare_parameter<std::string>("cmd_vel_eff_topic", "/chassis/cmd_vel_eff");
    const std::string foc_wheel_topic =
        declare_parameter<std::string>("foc_wheel_topic", "/foc/wheel_states");
    const bool use_foc_wheel_feedback =
        declare_parameter<bool>("use_foc_wheel_feedback", true);
    const double wheel_diameter_m = declare_parameter<double>("wheel_diameter_m", 0.180);
    if (!std::isfinite(wheel_diameter_m) || wheel_diameter_m <= 0.0) {
      throw std::invalid_argument("wheel_diameter_m must be positive");
    }
    wheel_radius_m_ = 0.5 * wheel_diameter_m;
    feedback_publisher_ = std::make_unique<FeedbackPublisher>(*this, imu_topic);
    if (!cmd_vel_eff_topic.empty()) {
      cmd_vel_eff_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_eff_topic, 10);
    }

    auto logger = get_logger();
    auto clock = get_clock();
    core_ = std::make_unique<BridgeCore>(
        params,
        [logger, clock](const std::string& path, int baud) -> std::shared_ptr<SerialIo> {
          try {
            return std::shared_ptr<SerialIo>(OpenSerialPort(path, baud));
          } catch (const std::exception& e) {
            // Continue startup if port is absent; RX thread retries periodically.
            RCLCPP_WARN_THROTTLE(logger, *clock, 10000, "serial open failed: %s",
                                 std::string(e.what()).c_str());
            return nullptr;
          }
        },
        [] { return NowSeconds(); });

    // Separate arm/gripper subscriptions so one failure does not block /cmd_vel.
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist& msg) {
          if (estop_latched_.load(std::memory_order_acquire)) {
            if (cmd_vel_eff_pub_) {
              cmd_vel_eff_pub_->publish(geometry_msgs::msg::Twist{});
            }
            return;
          }
          if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.angular.z)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "ignoring non-finite /cmd_vel");
            return;
          }
          const double now_s = NowSeconds();
          odometry_->UpdateTwistCommand(msg.linear.x, msg.angular.z, now_s);
          double wz_eff = msg.angular.z;
          {
            std::lock_guard<std::mutex> lock(ext_imu_mutex_);
            const double imu_age = now_s - last_ext_imu_s_;
            const double raw_dt = (last_cmd_trim_s_ > 0.0) ? std::max(0.0, now_s - last_cmd_trim_s_) : 0.02;
            const double dt = (last_cmd_trim_s_ > 0.0)
                                  ? std::clamp(raw_dt, 0.002, 0.1)
                                  : 0.02;
            const double abs_wz = std::fabs(msg.angular.z);
            const double blend = std::clamp((abs_wz - 0.02) / 0.06, 0.0, 1.0);
            if (blend > 0.0 && has_ext_imu_wz_ && imu_age >= 0.0 && imu_age <= 0.25) {
              const double wz_err = msg.angular.z - ext_imu_wz_;
              const double max_trim = 0.25 * abs_wz * blend;
              const double raw_trim = 0.40 * wz_err + 1.80 * wz_trim_int_;
              const bool saturated =
                  (raw_trim >= max_trim && wz_err > 0.0) ||
                  (raw_trim <= -max_trim && wz_err < 0.0);
              if (!saturated) {
                wz_trim_int_ = std::clamp(wz_trim_int_ + wz_err * dt * blend, -0.35, 0.35);
              }
              const double trim = std::clamp(0.40 * wz_err + 1.80 * wz_trim_int_, -max_trim, max_trim);
              wz_eff = msg.angular.z + trim;
            } else {
              // Smooth exponential decay over actual elapsed time avoids stale windup after pauses.
              wz_trim_int_ *= std::exp(-5.0 * raw_dt);
            }
            last_cmd_trim_s_ = now_s;
          }
          if (cmd_vel_eff_pub_) {
            geometry_msgs::msg::Twist eff_msg = msg;
            eff_msg.angular.z = wz_eff;
            cmd_vel_eff_pub_->publish(eff_msg);
          }
          const std::string error =
              RunSerialOp(*core_, [&] { core_->OnCmdVel(msg.linear.x, wz_eff); });
          if (!error.empty()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "serial bridge I/O error: %s", error.c_str());
          }
        });
    if (!external_imu_topic.empty()) {
      external_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          external_imu_topic, rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::Imu& msg) {
            const auto& q = msg.orientation;
            const double gz = msg.angular_velocity.z;
            if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
                !std::isfinite(q.z) || !std::isfinite(q.w) || !std::isfinite(gz)) {
              return;
            }
            const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (norm_sq < 1e-12) {
              return;
            }
            const double inv_n = 1.0 / std::sqrt(norm_sq);
            const double qx = q.x * inv_n;
            const double qy = q.y * inv_n;
            const double qz = q.z * inv_n;
            const double qw = q.w * inv_n;
            const double yaw = std::atan2(2.0 * (qw * qz + qx * qy),
                                          1.0 - 2.0 * (qy * qy + qz * qz));
            if (!std::isfinite(yaw)) {
              return;
            }
            // Extract pitch for horizontal-plane travel projection on slopes.
            const double sin_pitch =
                std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
            const double pitch = std::asin(sin_pitch);
            const double now_s = NowSeconds();
            odometry_->UpdateImuSample(yaw, gz, now_s, pitch);
            std::lock_guard<std::mutex> lock(ext_imu_mutex_);
            ext_imu_wz_ = gz;
            last_ext_imu_s_ = now_s;
            has_ext_imu_wz_ = true;
          });
    }
    if (use_foc_wheel_feedback && !foc_wheel_topic.empty()) {
      foc_wheel_sub_ = create_subscription<sensor_msgs::msg::JointState>(
          foc_wheel_topic, rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::JointState& msg) {
            if (msg.velocity.size() < 6) {
              return;
            }
            std::array<double, 6> wheel_mps{};
            for (std::size_t i = 0; i < 6; ++i) {
              const double w = msg.velocity[i];
              if (!std::isfinite(w)) {
                return;
              }
              wheel_mps[i] = w * wheel_radius_m_;
            }
            odometry_->UpdateWheelVelocitiesMps(wheel_mps, NowSeconds());
          });
    }
    steer_fb_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
        "/esp32/steer_angles", 10,
        [this](const std_msgs::msg::Int16MultiArray& msg) {
          if (msg.data.size() < 4) {
            return;
          }
          std::array<double, 4> delta{};
          for (std::size_t i = 0; i < 4; ++i) {
            const int16_t tenths = msg.data[i];
            if (tenths < -9000) {
              return;  // unread steering servo sentinel
            }
            delta[i] = static_cast<double>(tenths) * (M_PI / 1800.0);
            if (steer_invert_) {
              delta[i] = -delta[i];  // feedback uses the same inverted servo frame as commands
            }
          }
          odometry_->UpdateSteerAnglesRad(delta, NowSeconds());
        });
    arm_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
        "/cmd_arm_joint", 10,
        [this](const std_msgs::msg::Int16MultiArray& msg) { OnArmJoint(msg); });
    gripper_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/cmd_gripper", 10, [this](const std_msgs::msg::UInt8& msg) {
          if (estop_latched_.load(std::memory_order_acquire)) {
            return;
          }
          const std::string error = RunSerialOp(*core_, [&] { core_->OnGripper(msg.data); });
          if (!error.empty()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "serial bridge I/O error: %s", error.c_str());
          }
        });
    estop_pub_ = create_publisher<std_msgs::msg::Bool>("/estop", 10);
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/estop", 10, [this](const std_msgs::msg::Bool& msg) {
          if (msg.data) {
            LatchEstop("received /estop");
          } else {
            estop_latched_.store(false, std::memory_order_release);
            SyncEstopToBoard();
            RCLCPP_INFO(get_logger(), "software E-STOP cleared via /estop");
          }
        });
    susp_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/chassis/suspension_cmd", 10,
        [this](const sensor_msgs::msg::JointState& msg) { OnSuspensionCmd(msg); });

    watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this] { OnWatchdog(); });
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    diag_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { PublishDiagnostics(); });

    if (publish_odom_ || publish_odom_tf_) {
      const auto period = std::chrono::duration<double>(1.0 / odom_rate_hz);
      odom_timer_ = create_wall_timer(
          std::chrono::duration_cast<std::chrono::nanoseconds>(period),
          [this] { odometry_->StepAndPublish(NowSeconds()); });
    }

    rx_stop_ = false;
    rx_thread_ = std::thread([this] { RxLoop(); });

    RCLCPP_INFO(get_logger(),
                "serial bridge: port=%s baud=%d wheelbase=%.2f max_vel=%.2f max_steer=%.1fdeg "
                "odom=%.0fHz enc_fb=%s imu_diff=%s",
                params.serial_port.c_str(), params.baud, params.kinematics.wheelbase_m,
                params.kinematics.max_linear_vel_mps,
                params.kinematics.max_steering_deg, odom_rate_hz,
                odom_cfg.use_encoder_feedback ? "on" : "off",
                odom_cfg.imu_use_differential_yaw ? "on" : "off");
  }

  ~SerialBridgeNode() override {
    SendStopFrames();
    {
      std::lock_guard<std::mutex> lock(rx_stop_mutex_);
      rx_stop_.store(true, std::memory_order_release);
    }
    rx_stop_cv_.notify_all();
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
  }

  /// Send zero-velocity stop frames on shutdown (SIGINT/SIGTERM); idempotent.
  void SendStopFrames() {
    if (stop_sent_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    const std::string error = RunSerialOp(*core_, [&] { core_->SendStop(); });
    if (!error.empty()) {
      RCLCPP_ERROR(get_logger(), "failed to send stop frames: %s", error.c_str());
    }
  }

 private:
  void OnSuspensionCmd(const sensor_msgs::msg::JointState& msg) {
    if (estop_latched_.load(std::memory_order_acquire)) {
      return;
    }
    static constexpr std::array<std::pair<const char*, const char*>, kRockerChannels> kJointNames = {{
        {"rocker_left_joint", "rocker_left"},
        {"rocker_right_joint", "rocker_right"},
        {"bogie_left_joint", "bogie_left"},
        {"bogie_right_joint", "bogie_right"},
    }};
    const std::size_t n = std::min(msg.name.size(), msg.position.size());
    bool updated = false;
    RockerArray rocker_copy{};
    {
      std::lock_guard<std::mutex> lock(rocker_mutex_);
      for (std::size_t k = 0; k < n; ++k) {
        const double pos_rad = msg.position[k];
        if (!std::isfinite(pos_rad)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "ignoring non-finite suspension position for joint '%s'",
                               msg.name[k].c_str());
          continue;
        }
        for (std::size_t i = 0; i < kJointNames.size(); ++i) {
          if (msg.name[k] == kJointNames[i].first || msg.name[k] == kJointNames[i].second) {
            const double scaled = std::clamp(
                pos_rad * (1800.0 / M_PI),
                static_cast<double>(meister::proto::kMinRocker),
                static_cast<double>(meister::proto::kMaxRocker));
            target_rocker_tenths_[i] = static_cast<int16_t>(std::lround(scaled));
            updated = true;
            break;
          }
        }
      }
      rocker_copy = target_rocker_tenths_;
    }
    if (!updated) {
      return;
    }
    const std::string error =
        RunSerialOp(*core_, [&] { core_->OnRocker(rocker_copy); });
    if (!error.empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "serial bridge I/O error: %s", error.c_str());
    }
  }

  void OnArmJoint(const std_msgs::msg::Int16MultiArray& msg) {
    if (estop_latched_.load(std::memory_order_acquire)) {
      return;
    }
    // Ignore mismatched channel counts instead of throwing inside callback.
    bool accepted = false;
    const std::string error =
        RunSerialOp(*core_, [&] { accepted = core_->OnArmJoint(msg.data); });
    if (!error.empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "serial bridge I/O error: %s", error.c_str());
      return;
    }
    if (!accepted) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "cmd_arm_joint: expected %zu values, got %zu; ignored",
                           kArmChannels, msg.data.size());
    }
  }

  void PublishDiagnostics() {
    if (!diag_pub_ || diag_pub_->get_subscription_count() == 0 || !odometry_) {
      return;
    }
    const uint8_t flags = odometry_->DegradedFlags();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "umeonigiri_serial_bridge: odometry";
    status.hardware_id = "odometry";
    status.level = (flags == 0) ? diagnostic_msgs::msg::DiagnosticStatus::OK
                                : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = (flags == 0) ? "ok" : "degraded";
    auto add_kv = [&](const char* key, bool active) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = active ? "1" : "0";
      status.values.push_back(std::move(kv));
    };
    add_kv("degraded_foc_timeout", (flags & 1u) != 0);
    add_kv("degraded_imu_timeout", (flags & 2u) != 0);
    add_kv("degraded_steer_feedback_missing", (flags & 4u) != 0);
    add_kv("degraded_multi_wheel_slip", (flags & 8u) != 0);

    // v2 kFbState diagnostics (stateFlags / error flags / E-STOP / sequence / counters / uptime).
    diagnostic_msgs::msg::DiagnosticStatus fb_status;
    fb_status.name = "umeonigiri_serial_bridge: esp32_state";
    fb_status.hardware_id = "esp32_main_board";
    const bool estop_now = estop_latched_.load(std::memory_order_acquire);
    const bool link_open = link_was_open_.load(std::memory_order_acquire);
    const bool has_fb = last_feedback_s_.load(std::memory_order_acquire) >= 0.0;
    const uint8_t state_flags = fb_state_flags_.load(std::memory_order_relaxed);
    const uint8_t error_flags = fb_error_flags_.load(std::memory_order_relaxed);
    const uint8_t estop_reason = fb_estop_reason_.load(std::memory_order_relaxed);
    const bool fb_warn = error_flags != 0 || estop_reason != 0 ||
                         (state_flags & 0x08u) != 0;  // kStateHeartbeatTimeout
    if (estop_now) {
      fb_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      fb_status.message = "estop_latched";
    } else if (!link_open || !has_fb) {
      fb_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      fb_status.message = "disconnected";
    } else if (fb_warn) {
      fb_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      fb_status.message = "warn";
    } else {
      fb_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      fb_status.message = "ok";
    }
    auto add_kv_str = [&](const char* key, uint32_t value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = std::to_string(value);
      fb_status.values.push_back(std::move(kv));
    };
    add_kv_str("state_flags", state_flags);
    add_kv_str("error_flags", error_flags);
    add_kv_str("estop_reason", estop_reason);
    add_kv_str("last_rx_seq", fb_last_rx_seq_.load(std::memory_order_relaxed));
    add_kv_str("rx_crc_err", fb_rx_crc_err_.load(std::memory_order_relaxed));
    add_kv_str("bus_err_cnt", fb_bus_err_cnt_.load(std::memory_order_relaxed));
    add_kv_str("uptime_ms", fb_uptime_ms_.load(std::memory_order_relaxed));
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    arr.status.push_back(std::move(status));
    arr.status.push_back(std::move(fb_status));
    diag_pub_->publish(arr);
  }

  /// Latch /estop=true locally and broadcast it so FOC and the UI observe the same stop.
  void LatchEstop(const char* reason) {
    if (estop_latched_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(ext_imu_mutex_);
      wz_trim_int_ = 0.0;
      last_cmd_trim_s_ = -1.0;
    }
    if (cmd_vel_eff_pub_) {
      cmd_vel_eff_pub_->publish(geometry_msgs::msg::Twist{});
    }
    RCLCPP_ERROR(get_logger(), "serial bridge E-STOP latched: %s", reason);
    if (estop_pub_ && rclcpp::ok()) {
      std_msgs::msg::Bool msg;
      msg.data = true;
      estop_pub_->publish(msg);
    }
    SyncEstopToBoard();
  }

  /// Reconcile the main-board E-STOP frame with the latched state (retries after link loss).
  void SyncEstopToBoard() {
    const bool desired = estop_latched_.load(std::memory_order_acquire);
    const int desired_state = desired ? 1 : 0;
    if (estop_board_state_.load(std::memory_order_acquire) == desired_state) {
      return;
    }
    bool wrote = false;
    uint8_t sent_seq = 0;
    const std::string error = RunSerialOp(*core_, [&] {
      wrote = core_->SendEstop(desired, meister::proto::kEstopSourceOperator,
                               desired ? nullptr : &sent_seq);
    });
    if (wrote) {
      estop_board_state_.store(desired_state, std::memory_order_release);
      if (!desired) {
        estop_clear_seq_.store(sent_seq, std::memory_order_release);
        estop_clear_time_s_.store(NowSeconds(), std::memory_order_release);
      }
    } else if (!error.empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "serial bridge E-STOP frame I/O error: %s", error.c_str());
    }
  }

  void OnWatchdog() {
    const double now_s = NowSeconds();
    // 10 Hz deadman heartbeat (main_board fails safe to neutral/hold after 500 ms silence).
    const std::string hb_error = RunSerialOp(*core_, [&] {
      core_->SendHeartbeat(UptimeMilliseconds(), false);
    });
    if (!hb_error.empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "serial bridge heartbeat I/O error: %s", hb_error.c_str());
    }
    // Retry a pending E-STOP clear frame after a reconnect even when not latched.
    SyncEstopToBoard();
    if (estop_latched_.load(std::memory_order_acquire)) {
      // Keep zero twist flowing to the FOC bridge and replay the main-board frame after reconnect.
      if (cmd_vel_eff_pub_) {
        cmd_vel_eff_pub_->publish(geometry_msgs::msg::Twist{});
      }
      return;
    }
    if (link_was_open_.load(std::memory_order_acquire) && core_->IsLinkOpen()) {
      const double last_feedback = last_feedback_s_.load(std::memory_order_acquire);
      if (last_feedback > 0.0 && now_s - last_feedback > kMainBoardFeedbackTimeoutS) {
        LatchEstop("main_board feedback timeout");
        return;
      }
    }
    WatchdogVerdict verdict;
    const std::string error =
        RunSerialOp(*core_, [&] { verdict = core_->OnWatchdog(NowSeconds()); });
    if (!error.empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "serial bridge I/O error: %s", error.c_str());
      return;
    }
    if (verdict.arm_idle_started) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "arm command timeout -> holding last target");
    }
    if (verdict.send_stop) {
      {
        std::lock_guard<std::mutex> lock(ext_imu_mutex_);
        wz_trim_int_ = 0.0;
        last_cmd_trim_s_ = -1.0;
      }
      if (cmd_vel_eff_pub_) {
        cmd_vel_eff_pub_->publish(geometry_msgs::msg::Twist{});
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cmd_vel timeout -> stop");
    }
  }

  void InterruptibleSleepMs(int ms) {
    std::unique_lock<std::mutex> lock(rx_stop_mutex_);
    rx_stop_cv_.wait_for(
        lock, std::chrono::milliseconds(ms),
        [this] { return rx_stop_.load(std::memory_order_acquire) || !rclcpp::ok(); });
  }

  void RxLoop() {
    std::vector<Feedback> states;
    std::vector<uint8_t> fb_errors;
    std::vector<ImuReport> imus;
    std::vector<ArmFeedback> arm_fbs;
    std::vector<SteerFeedback> steer_fbs;
    std::vector<ServoHealth> servo_healths;
    std::string error;

    while (!rx_stop_.load(std::memory_order_acquire) && rclcpp::ok()) {
      states.clear();
      fb_errors.clear();
      imus.clear();
      arm_fbs.clear();
      steer_fbs.clear();
      servo_healths.clear();
      error.clear();
      if (!core_->CurrentLink(&error)) {
        // error is empty while waiting for next reopen interval.
        // Factory already logs the underlying OS error (throttled); skip redundant generic message.
        if (!error.empty() && error != "factory returned no link") {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                               "serial open failed: %s", error.c_str());
        }
        if (link_was_open_.exchange(false, std::memory_order_acq_rel)) {
          LatchEstop("main_board serial link lost");
        }
        InterruptibleSleepMs(500);
        continue;
      }
      if (!link_was_open_.exchange(true, std::memory_order_acq_rel)) {
        // Grace period starts when the link (re)opens; feedback must follow within the timeout.
        last_feedback_s_.store(NowSeconds(), std::memory_order_release);
        estop_board_state_.store(-1, std::memory_order_release);
      }
      bool rx_ok = false;
      const std::string rx_error = RunSerialOp(
          *core_, [&] {
            rx_ok = core_->RxOnce(&states, &fb_errors, kRxTimeoutMs, &imus, &arm_fbs,
                                  &steer_fbs, &servo_healths);
          });
      if (!rx_error.empty()) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "serial bridge I/O error: %s", rx_error.c_str());
        LatchEstop("main_board serial I/O error");
        InterruptibleSleepMs(100);
        continue;
      }
      if (!rx_ok) {
        InterruptibleSleepMs(100);
        continue;
      }
      const double rx_now = NowSeconds();
      if (!states.empty() || !imus.empty() || !arm_fbs.empty() || !steer_fbs.empty() ||
          !servo_healths.empty()) {
        last_feedback_s_.store(rx_now, std::memory_order_release);
      }
      for (const auto& fb : states) {
        const uint8_t clear_seq = estop_clear_seq_.load(std::memory_order_acquire);
        const double clear_time = estop_clear_time_s_.load(std::memory_order_acquire);
        if (fb.EstopActive() && !DeferEstopFeedback(fb.last_rx_seq, clear_seq,
                                                     rx_now, clear_time)) {
          LatchEstop("main_board reported E-STOP");
        }
        fb_state_flags_.store(fb.state, std::memory_order_relaxed);
        fb_error_flags_.store(fb.error_flags, std::memory_order_relaxed);
        fb_estop_reason_.store(fb.estop_reason, std::memory_order_relaxed);
        fb_last_rx_seq_.store(fb.last_rx_seq, std::memory_order_relaxed);
        fb_rx_crc_err_.store(fb.rx_crc_err, std::memory_order_relaxed);
        fb_bus_err_cnt_.store(fb.bus_err_cnt, std::memory_order_relaxed);
        fb_uptime_ms_.store(fb.uptime_ms, std::memory_order_relaxed);
        if (fb.has_encoders) {
          odometry_->UpdateWheelFeedback(fb, rx_now);
        }
        feedback_publisher_->PublishState(fb);
      }
      for (const auto& imu : imus) {
        bool external_imu_fresh = false;
        {
          std::lock_guard<std::mutex> lock(ext_imu_mutex_);
          external_imu_fresh = ExternalImuOwnsFusion(
              external_imu_enabled_, has_ext_imu_wz_, rx_now, last_ext_imu_s_);
        }
        if (!external_imu_fresh) {
          odometry_->UpdateImuReport(imu, rx_now);
        }
        feedback_publisher_->PublishImu(imu);
      }
      for (const auto& arm_fb : arm_fbs) {
        feedback_publisher_->PublishArmFeedback(arm_fb);
      }
      for (const auto& steer_fb : steer_fbs) {
        feedback_publisher_->PublishSteerFeedback(steer_fb);
      }
      for (const auto& health : servo_healths) {
        feedback_publisher_->PublishServoHealth(health);
      }
      for (uint8_t code : fb_errors) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "ESP32 error frame: code=%u", static_cast<unsigned>(code));
      }
    }
  }

  std::unique_ptr<BridgeCore> core_;
  std::unique_ptr<OdometryPublisher> odometry_;
  std::unique_ptr<FeedbackPublisher> feedback_publisher_;
  bool publish_odom_{true};
  bool publish_odom_tf_{true};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_footprint"};

  std::atomic<bool> rx_stop_{false};
  std::mutex rx_stop_mutex_;
  std::condition_variable rx_stop_cv_;
  std::thread rx_thread_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_eff_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr foc_wheel_sub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr steer_fb_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  bool steer_invert_{false};
  double wheel_radius_m_{0.090};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr external_imu_sub_;
  std::mutex ext_imu_mutex_;
  bool has_ext_imu_wz_{false};
  double ext_imu_wz_{0.0};
  double last_ext_imu_s_{-1.0};
  double last_cmd_trim_s_{-1.0};
  double wz_trim_int_{0.0};
  bool external_imu_enabled_{false};
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr arm_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr gripper_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  std::atomic<bool> estop_latched_{false};
  // Last E-STOP state (1/0) acknowledged by the main board; -1 = unknown for this link.
  std::atomic<int> estop_board_state_{-1};
  std::atomic<uint8_t> estop_clear_seq_{0};
  std::atomic<double> estop_clear_time_s_{-1.0};
  std::atomic<uint8_t> fb_state_flags_{0};
  std::atomic<uint8_t> fb_error_flags_{0};
  std::atomic<uint8_t> fb_estop_reason_{0};
  std::atomic<uint8_t> fb_last_rx_seq_{0};
  std::atomic<uint16_t> fb_rx_crc_err_{0};
  std::atomic<uint16_t> fb_bus_err_cnt_{0};
  std::atomic<uint32_t> fb_uptime_ms_{0};
  // Last link state observed by RxLoop/watchdog (detects drop and reopen transitions).
  std::atomic<bool> link_was_open_{false};
  std::atomic<double> last_feedback_s_{-1.0};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr susp_sub_;
  std::mutex rocker_mutex_;
  RockerArray target_rocker_tenths_{};
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::TimerBase::SharedPtr odom_timer_;
  std::atomic<bool> stop_sent_{false};
};

}  // namespace umeonigiri_serial_bridge

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_serial_bridge::SerialBridgeNode)
#else
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<umeonigiri_serial_bridge::SerialBridgeNode> node;
  try {
    node = std::make_shared<umeonigiri_serial_bridge::SerialBridgeNode>();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger(umeonigiri_serial_bridge::kNodeName), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  node->SendStopFrames();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
#endif
