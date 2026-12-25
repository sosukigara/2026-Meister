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

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "umeonigiri_serial_bridge/foc_bridge_core.hpp"
#include "umeonigiri_serial_bridge/frames.hpp"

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
    params.kinematics.max_linear_vel_mps = declare_parameter<double>("max_linear_vel", 0.396);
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
        rmw_qos_profile_services_default, service_cb_group_);

    stop_srv_ = create_service<std_srvs::srv::Trigger>(
        "/foc/stop",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          core_->StopAll();
          res->success = true;
          res->message = "All 3 FOC boards stopped (S)";
        },
        rmw_qos_profile_services_default, service_cb_group_);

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
