#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "umeonigiri_serial_bridge/foc_bridge_core.hpp"
#include "umeonigiri_serial_bridge/frames.hpp"
#include "umeonigiri_serial_bridge/msg/foc_board_state.hpp"
#include "umeonigiri_serial_bridge/msg/foc_command.hpp"
#include "umeonigiri_serial_bridge/msg/foc_debug.hpp"
#include "umeonigiri_serial_bridge/msg/foc_fault_event.hpp"

namespace umeonigiri_serial_bridge {
namespace {

constexpr char kNodeName[] = "umeonigiri_foc_bridge";

double NowSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

class FocBridgeNode final : public rclcpp::Node {
 public:
  FocBridgeNode() : Node(kNodeName) {
    // Arm handshake blocks for seconds; E-STOP/stop services must stay responsive concurrently.
    service_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    FocBridgeParams params;
    params.boards[0].port = declare_parameter<std::string>("front_port", "");
    params.boards[1].port = declare_parameter<std::string>("mid_port", "");
    params.boards[2].port = declare_parameter<std::string>("rear_port", "");
    params.boards[0].invert_m0 = declare_parameter<bool>("front_invert_m0", false);
    params.boards[0].invert_m1 = declare_parameter<bool>("front_invert_m1", false);
    params.boards[1].invert_m0 = declare_parameter<bool>("mid_invert_m0", false);
    params.boards[1].invert_m1 = declare_parameter<bool>("mid_invert_m1", false);
    params.boards[2].invert_m0 = declare_parameter<bool>("rear_invert_m0", false);
    params.boards[2].invert_m1 = declare_parameter<bool>("rear_invert_m1", false);
    params.baud = declare_parameter<int>("baud", kFocConsoleBaud);
    const std::string protocol_str =
        declare_parameter<std::string>("protocol", kFocConsoleProtocol);
    if (protocol_str == "sl_proto") {
      params.protocol = FocProtocol::kBinarySlProto;
    } else if (protocol_str == "ascii") {
      params.protocol = FocProtocol::kAscii;
    } else {
      throw std::invalid_argument("protocol must be 'sl_proto' or 'ascii'");
    }
    params.kinematics.wheelbase_m = declare_parameter<double>("wheelbase", 0.6075);
    params.kinematics.track_width_m = declare_parameter<double>("track_width", 0.3425);
    params.kinematics.use_4ws_ackermann = declare_parameter<bool>("use_4ws_ackermann", true);
    params.kinematics.max_linear_vel_mps = declare_parameter<double>("max_linear_vel", 0.339);
    params.kinematics.max_steering_deg = declare_parameter<double>("max_steering_deg", 30.0);
    params.wheel_diameter_m = declare_parameter<double>("wheel_diameter_m", 0.180);
    params.gear_ratio = declare_parameter<double>("gear_ratio", 20.0);
    // Plan B (openloop_front/mid/rear) bench-verified 6WD ceiling: 6.0 motor rps, 1.5 A I/f limit.
    params.max_motor_rps = declare_parameter<double>("max_motor_rps", 6.0);
    params.current_limit_a = declare_parameter<double>("current_limit_a", 1.5);
    params.cmd_timeout_s = declare_parameter<double>("cmd_timeout", 0.5);
    params.arm_settle_s = declare_parameter<double>("arm_settle_s", 2.5);
    params.enable_wheel_sync = declare_parameter<bool>("enable_wheel_sync", true);
    params.sync_slowdown_min_scale = declare_parameter<double>("sync_slowdown_min_scale", 0.40);
    params.sync_lag_threshold_ratio = declare_parameter<double>("sync_lag_threshold_ratio", 0.65);
    params.sync_accel_grace_s = declare_parameter<double>("sync_accel_grace_s", 0.30);
    const double raw_control_hz = declare_parameter<double>("control_hz", 20.0);
    const std::string cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const bool publish_debug = declare_parameter<bool>("publish_debug", true);

    // Fail fast at startup rather than throwing inside rclcpp::spin callback.
    if (params.baud <= 0) {
      throw std::invalid_argument("baud must be positive");
    }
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
    if (!std::isfinite(params.wheel_diameter_m) || params.wheel_diameter_m <= 0.0) {
      throw std::invalid_argument("wheel_diameter_m must be positive");
    }
    if (!std::isfinite(params.gear_ratio) || params.gear_ratio <= 0.0) {
      throw std::invalid_argument("gear_ratio must be positive");
    }
    if (!std::isfinite(params.max_motor_rps) || params.max_motor_rps <= 0.0) {
      throw std::invalid_argument("max_motor_rps must be positive");
    }
    if (!std::isfinite(params.current_limit_a) || params.current_limit_a <= 0.0) {
      throw std::invalid_argument("current_limit_a must be positive");
    }
    if (!std::isfinite(params.cmd_timeout_s) || params.cmd_timeout_s <= 0.0) {
      throw std::invalid_argument("cmd_timeout must be positive");
    }
    if (!std::isfinite(params.arm_settle_s) || params.arm_settle_s < 0.0) {
      throw std::invalid_argument("arm_settle_s must be non-negative");
    }
    if (!std::isfinite(params.sync_slowdown_min_scale) ||
        params.sync_slowdown_min_scale <= 0.0 || params.sync_slowdown_min_scale > 1.0) {
      throw std::invalid_argument("sync_slowdown_min_scale must be in (0, 1]");
    }
    if (!std::isfinite(params.sync_lag_threshold_ratio) ||
        params.sync_lag_threshold_ratio <= 0.0 || params.sync_lag_threshold_ratio > 1.0) {
      throw std::invalid_argument("sync_lag_threshold_ratio must be in (0, 1]");
    }
    if (!std::isfinite(params.sync_accel_grace_s) || params.sync_accel_grace_s < 0.0) {
      throw std::invalid_argument("sync_accel_grace_s must be non-negative");
    }
    if (!std::isfinite(raw_control_hz) || raw_control_hz <= 0.0) {
      throw std::invalid_argument("control_hz must be positive");
    }
    const double control_hz = std::clamp(raw_control_hz, 5.0, 200.0);

    core_ = std::make_unique<FocBridgeCore>(
        params,
        [this](const std::string& path, int baud) -> std::shared_ptr<SerialIo> {
          try {
            return std::shared_ptr<SerialIo>(OpenSerialPort(path, baud));
          } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "FOC serial open failed (%s): %s", path.c_str(), e.what());
            return nullptr;
          }
        },
        [] { return NowSeconds(); });

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic, 10, [this](const geometry_msgs::msg::Twist& msg) {
          if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.angular.z)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "ignoring non-finite %s", cmd_vel_topic_.c_str());
            return;
          }
          core_->OnCmdVel(msg.linear.x, msg.angular.z);
        });
    cmd_vel_topic_ = cmd_vel_topic;

    estop_pub_ = create_publisher<std_msgs::msg::Bool>("/estop", 10);
    rclcpp::SubscriptionOptions estop_options;
    estop_options.callback_group = service_cb_group_;
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/estop", 10, [this](const std_msgs::msg::Bool& msg) {
          estop_active_.store(msg.data, std::memory_order_release);
          if (msg.data) {
            core_->EmergencyStopAll();
            RCLCPP_WARN(get_logger(), "FOC E-STOP asserted via /estop -> all boards stopped");
          } else {
            RCLCPP_INFO(get_logger(), "FOC E-STOP cleared via /estop (re-arm via /foc/arm required)");
          }
        },
        estop_options);

    wheel_pub_ = create_publisher<sensor_msgs::msg::JointState>("/foc/wheel_states", 10);
    wheel_state_msg_.name = {"fl_wheel", "fr_wheel", "ml_wheel",
                             "mr_wheel", "rl_wheel", "rr_wheel"};
    wheel_state_msg_.velocity.assign(6, 0.0);

    board_state_pub_ =
        create_publisher<umeonigiri_serial_bridge::msg::FocBoardState>("/foc/board_state", 50);
    if (publish_debug) {
      debug_pub_ = create_publisher<umeonigiri_serial_bridge::msg::FocDebug>("/foc/debug", 50);
    }
    fault_event_pub_ =
        create_publisher<umeonigiri_serial_bridge::msg::FocFaultEvent>("/foc/fault_event", 10);
    command_pub_ = create_publisher<umeonigiri_serial_bridge::msg::FocCommand>("/foc/command", 50);

    FocTelemetryCallbacks telemetry;
    telemetry.on_board_state =
        [this](std::size_t board_idx, uint8_t seq, const sl_proto::DualStateFeedback& fb) {
          const auto pub = board_state_pub_;
          if (!pub || pub->get_subscription_count() == 0) {
            return;
          }
          umeonigiri_serial_bridge::msg::FocBoardState msg;
          msg.header.stamp = now();
          msg.board = static_cast<uint8_t>(board_idx);
          msg.seq = seq;
          msg.wheel_mrad = {fb.m0.wheel_mrad, fb.m1.wheel_mrad};
          msg.vel_rps_x100 = {fb.m0.vel_rps_x100, fb.m1.vel_rps_x100};
          msg.iq_ma = {fb.m0.iq_ma, fb.m1.iq_ma};
          msg.id_ma = {fb.m0.id_ma, fb.m1.id_ma};
          msg.st_flags = {fb.m0.st_flags, fb.m1.st_flags};
          msg.vin_mv = fb.vin_mv;
          msg.ibus_ma = fb.ibus_ma;
          msg.thermal_pct = fb.thermal_pct;
          msg.fault_code = fb.fault_code;
          msg.rx_crc_err = fb.rx_crc_err;
          pub->publish(msg);
        };
    if (publish_debug) {
      telemetry.on_debug =
          [this](std::size_t board_idx, uint8_t seq, const sl_proto::DebugStateFeedback& fb) {
            const auto pub = debug_pub_;
            if (!pub || pub->get_subscription_count() == 0) {
              return;
            }
            umeonigiri_serial_bridge::msg::FocDebug msg;
            msg.header.stamp = now();
            msg.board = static_cast<uint8_t>(board_idx);
            msg.seq = seq;
            msg.uptime_ms = fb.uptime_ms;
            msg.loop_foc_hz_x10 = fb.loop_foc_hz_x10;
            msg.rx_crc_err = fb.rx_crc_err;
            msg.tx_drop = fb.tx_drop;
            msg.guard_tripped = fb.guard_tripped;
            msg.fault_code = fb.fault_code;
            for (std::size_t i = 0; i < 6; ++i) {
              msg.as5600_stats[i] = fb.as5600_stats[i];
            }
            const sl_proto::DebugChannel& c0 = fb.ch[0];
            const sl_proto::DebugChannel& c1 = fb.ch[1];
            msg.vel_cmd_rps_x100 = {c0.vel_cmd_rps_x100, c1.vel_cmd_rps_x100};
            msg.vel_obs_rps_x100 = {c0.vel_obs_rps_x100, c1.vel_obs_rps_x100};
            msg.vq_mv = {c0.vq_mv, c1.vq_mv};
            msg.vd_mv = {c0.vd_mv, c1.vd_mv};
            msg.iq_cmd_ma = {c0.iq_cmd_ma, c1.iq_cmd_ma};
            msg.id_cmd_ma = {c0.id_cmd_ma, c1.id_cmd_ma};
            msg.iq_ma = {c0.iq_ma, c1.iq_ma};
            msg.id_ma = {c0.id_ma, c1.id_ma};
            msg.ilim_ma = {c0.ilim_ma, c1.ilim_ma};
            msg.peak_ma = {c0.peak_ma, c1.peak_ma};
            msg.integrator_ma = {c0.integrator_ma, c1.integrator_ma};
            msg.outer_trim_rps_x100 = {c0.outer_trim_rps_x100, c1.outer_trim_rps_x100};
            msg.phase_err_cdeg = {c0.phase_err_cdeg, c1.phase_err_cdeg};
            msg.as5600_raw = {c0.as5600_raw, c1.as5600_raw};
            msg.flux_permille = {c0.flux_permille, c1.flux_permille};
            msg.disturb_d_mv = {c0.disturb_d_mv, c1.disturb_d_mv};
            msg.theta_flux_cdeg = {c0.theta_flux_cdeg, c1.theta_flux_cdeg};
            msg.state = {c0.state, c1.state};
            msg.flags = {c0.flags, c1.flags};
            msg.resync_count = {c0.resync_count, c1.resync_count};
            msg.fault_reason = {c0.fault_reason, c1.fault_reason};
            pub->publish(msg);
          };
    }
    telemetry.on_fault = [this](std::size_t board_idx, uint8_t seq,
                                const sl_proto::FaultEvent& ev) {
      (void)seq;
      const auto pub = fault_event_pub_;
      if (!pub || pub->get_subscription_count() == 0) {
        return;
      }
      umeonigiri_serial_bridge::msg::FocFaultEvent msg;
      msg.header.stamp = now();
      msg.board = static_cast<uint8_t>(board_idx);
      msg.ch = ev.ch;
      msg.fault_code = ev.fault_code;
      msg.peak_ma = ev.peak_ma;
      msg.vin_mv = ev.vin_mv;
      msg.uptime_ms = ev.uptime_ms;
      pub->publish(msg);
    };
    telemetry.on_command =
        [this](std::size_t board_idx, uint8_t seq, const sl_proto::DualVelCommand& cmd) {
          const auto pub = command_pub_;
          if (!pub || pub->get_subscription_count() == 0) {
            return;
          }
          umeonigiri_serial_bridge::msg::FocCommand msg;
          msg.header.stamp = now();
          msg.board = static_cast<uint8_t>(board_idx);
          msg.seq = seq;
          msg.m_rps_x100 = {cmd.m0_rps_x100, cmd.m1_rps_x100};
          msg.flags = cmd.flags;
          pub->publish(msg);
        };
    core_->SetTelemetryCallbacks(std::move(telemetry));

    arm_srv_ = create_service<std_srvs::srv::Trigger>(
        "/foc/arm",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          if (estop_active_.load(std::memory_order_acquire)) {
            res->success = false;
            res->message = "E-STOP is active; clear /estop before arming";
            return;
          }
          std::string err;
          res->success = core_->ArmAll(&err);
          if (!res->success) {
            // Handshake/role failure is fail-closed: latch and broadcast E-STOP immediately.
            LatchEstop(err.c_str());
            res->message = err;
          } else {
            res->message = "All 3 FOC boards armed (R + CAL_OK)";
          }
        },
        rclcpp::ServicesQoS(), service_cb_group_);

    stop_srv_ = create_service<std_srvs::srv::Trigger>(
        "/foc/stop",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          core_->StopAll();
          res->success = true;
          res->message = "All 3 FOC boards stopped (S)";
        },
        rclcpp::ServicesQoS(), service_cb_group_);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / control_hz));
    ctrl_timer_ = create_wall_timer(period, [this] {
      core_->StepControl(NowSeconds());
      const bool faulted = core_->is_faulted();
      // Latch only on the fault rising edge: a fault stays latched in the core until the
      // next /foc/arm, so re-checking each tick would re-assert /estop right after a release.
      if (faulted && !fault_reported_) {
        LatchEstop("FOC fault detected during control step");
      }
      fault_reported_ = faulted;
      PublishWheelStates();
    });

    rx_stop_ = false;
    for (std::size_t i = 0; i < kFocBoardCount; ++i) {
      rx_threads_[i] = std::thread([this, i] { RxLoop(i); });
    }

    RCLCPP_INFO(get_logger(),
                "FOC bridge ready (front=%s mid=%s rear=%s baud=%d proto=%s max_vel=%.2fm/s max_rps=%.1f)",
                params.boards[0].port.c_str(), params.boards[1].port.c_str(),
                params.boards[2].port.c_str(), params.baud, protocol_str.c_str(),
                params.kinematics.max_linear_vel_mps, params.max_motor_rps);
  }

  ~FocBridgeNode() override {
    rx_stop_ = true;
    for (auto& t : rx_threads_) {
      if (t.joinable()) {
        t.join();
      }
    }
    if (core_) {
      core_->StopAll();
    }
  }

 private:
  /// Latch /estop=true locally and broadcast it so serial_bridge + UI stop as well.
  void LatchEstop(const char* reason) {
    if (estop_active_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    RCLCPP_ERROR(get_logger(), "FOC E-STOP latched: %s -> publishing /estop", reason);
    if (estop_pub_ && rclcpp::ok()) {
      std_msgs::msg::Bool msg;
      msg.data = true;
      estop_pub_->publish(msg);
    }
  }

  void PublishWheelStates() {
    if (!core_->has_fresh_wheel_feedback(NowSeconds())) {
      return;
    }
    const auto rad_s = core_->measured_wheel_rad_s();
    wheel_state_msg_.header.stamp = now();
    std::copy(rad_s.begin(), rad_s.end(), wheel_state_msg_.velocity.begin());
    wheel_pub_->publish(wheel_state_msg_);
  }

  void RxLoop(std::size_t idx) {
    while (!rx_stop_ && rclcpp::ok()) {
      std::string fault;
      if (!core_->PollRx(idx, 20, &fault)) {
        if (!fault.empty()) {
          LatchEstop(fault.c_str());
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }
      if (!fault.empty()) {
        LatchEstop(fault.c_str());
      }
    }
  }

  std::unique_ptr<FocBridgeCore> core_;
  std::atomic<bool> rx_stop_{false};
  std::atomic<bool> estop_active_{false};
  rclcpp::CallbackGroup::SharedPtr service_cb_group_;
  bool fault_reported_{false};
  std::array<std::thread, kFocBoardCount> rx_threads_;
  std::string cmd_vel_topic_{"/cmd_vel"};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheel_pub_;
  rclcpp::Publisher<umeonigiri_serial_bridge::msg::FocBoardState>::SharedPtr board_state_pub_;
  rclcpp::Publisher<umeonigiri_serial_bridge::msg::FocDebug>::SharedPtr debug_pub_;
  rclcpp::Publisher<umeonigiri_serial_bridge::msg::FocFaultEvent>::SharedPtr fault_event_pub_;
  rclcpp::Publisher<umeonigiri_serial_bridge::msg::FocCommand>::SharedPtr command_pub_;
  sensor_msgs::msg::JointState wheel_state_msg_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::TimerBase::SharedPtr ctrl_timer_;
};

}  // namespace
}  // namespace umeonigiri_serial_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<umeonigiri_serial_bridge::FocBridgeNode> node;
  try {
    node = std::make_shared<umeonigiri_serial_bridge::FocBridgeNode>();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger(umeonigiri_serial_bridge::kNodeName), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
