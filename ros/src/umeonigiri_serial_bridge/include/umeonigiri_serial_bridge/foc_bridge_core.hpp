#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>

#include "sl_protocol.h"
#include "umeonigiri_serial_bridge/kinematics.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

/// Physical axle boards mapped to 6-wheel order [FL, FR, ML, MR, RL, RR].
enum class FocBoardRole : std::size_t {
  kFront = 0,
  kMid = 1,
  kRear = 2,
};

/// Wire protocol used to talk to the 3x MKS ESP32 FOC V2.0 boards.
enum class FocProtocol {
  kAscii,          // Legacy foc_rover / CLI text protocol
  kBinarySlProto,  // Production foc_sensorless CRC-8 binary protocol (sl_proto)
};

constexpr std::size_t kFocBoardCount = 3;

// Single definition of the production FOC serial link parameters (foc_sensorless + sl_proto).
// Keep in sync with:
//   firmware/foc_sensorless/include/sl_config.h (kSerialBaud)
//   firmware/foc_sensorless/platformio.ini (monitor_speed)
//   real_robot.launch.py (foc_baud / foc_protocol defaults)
constexpr int kFocConsoleBaud = 460800;
constexpr const char* kFocConsoleProtocol = "sl_proto";

inline const char* FocRoleName(FocBoardRole role) noexcept {
  switch (role) {
    case FocBoardRole::kFront: return "FRONT";
    case FocBoardRole::kMid: return "MID";
    case FocBoardRole::kRear: return "REAR";
  }
  return "UNKNOWN";
}

struct FocBoardConfig {
  std::string port;
  bool invert_m0 = false;
  bool invert_m1 = false;
};

struct FocBridgeParams {
  std::array<FocBoardConfig, kFocBoardCount> boards;
  int baud = kFocConsoleBaud;
  FocProtocol protocol = FocProtocol::kBinarySlProto;
  TwistKinematics kinematics = [] {
    TwistKinematics k;
    k.wheelbase_m = 0.6075;
    k.track_width_m = 0.3425;
    // LA8308 90KV @ 12V, 20:1 gearbox, phi180mm (CAD P0038_EPDM_T10): FOC 12 rps / 20 * pi * 0.18 = 0.339 m/s.
    k.max_linear_vel_mps = 0.339;
    k.max_steering_deg = 30.0;
    k.use_4ws_ackermann = true;
    return k;
  }();
  double wheel_diameter_m = 0.180;
  double gear_ratio = 20.0;
  double max_motor_rps = 12.0;   // Matches foc_rover kClosedLoopMaxRps (12.0 rps).
  double current_limit_a = 1.0;  // Safe default matching foc_rover L command.
  double cmd_timeout_s = 0.5;
  double arm_settle_s = 2.5;     // Post-arm calibration settle window before streaming W commands.
  // Cooperative 6-wheel speed sync: slows all 6 wheels uniformly if any wheel lags or resyncs.
  bool enable_wheel_sync = true;
  double sync_slowdown_min_scale = 0.40;
  double sync_lag_threshold_ratio = 0.65;
  double sync_min_target_rps = 1.0;
  double sync_stale_timeout_s = 0.5;
  // Suppress lag-based sync for this long after the target command rises (inertia looks like lag).
  double sync_accel_grace_s = 0.30;
};

struct FocTelemetrySample {
  double t_s = 0.0;
  int ch = 0;
  double mech_rad = 0.0;
  double vel_rps = 0.0;
  double iq_a = 0.0;
  std::string mode;
};

struct FocParsedLine {
  bool has_telemetry = false;
  FocTelemetrySample telemetry;
  bool is_fault = false;
  std::string fault_text;
  std::string role_name;
};

/// Convert wheel linear speed [m/s] to motor shaft speed [rev/s], clamped to ±max_motor_rps.
double LinearMpsToMotorRps(double v_mps, double wheel_diameter_m, double gear_ratio,
                           double max_motor_rps);

/// Convert motor shaft speed [rev/s] back to wheel angular velocity [rad/s].
double MotorRpsToWheelRadPerSec(double motor_rps, double gear_ratio) noexcept;

/// Format dual-channel foc_rover velocity commands: "M 0\nW <m0>\nM 1\nW <m1>\n".
std::string FormatWheelVelocityCommands(double rps_m0, double rps_m1);

/// Parse a single newline-stripped line from foc_rover serial output.
FocParsedLine ParseFocLine(const std::string& line);

/// Observation-only telemetry callbacks; empty functionals are disabled.
struct FocTelemetryCallbacks {
  std::function<void(std::size_t board_idx, uint8_t seq,
                     const sl_proto::DualStateFeedback&)>
      on_board_state;
  std::function<void(std::size_t board_idx, uint8_t seq,
                     const sl_proto::DebugStateFeedback&)>
      on_debug;
  std::function<void(std::size_t board_idx, uint8_t seq, const sl_proto::FaultEvent&)>
      on_fault;
  std::function<void(std::size_t board_idx, uint8_t seq, const sl_proto::DualVelCommand&)>
      on_command;
};

class FocBridgeCore {
 public:
  using LinkFactory = std::function<std::shared_ptr<SerialIo>(const std::string&, int)>;
  using Clock = std::function<double()>;

  FocBridgeCore(FocBridgeParams params, LinkFactory factory, Clock clock);

  /// Update target wheel speeds from /cmd_vel using 6W 4WS kinematics.
  void OnCmdVel(double vx, double wz);

  /// Send S, L <amps>, and C (AS5600 alignment) to all 3 boards.
  /// Returns false if any board link is unavailable.
  bool ArmAll(std::string* error = nullptr);

  /// Disarm and send S (stop + clear latch) to all 3 boards.
  void StopAll();

  /// Disarm and send S without clearing the latched fault state.
  void EmergencyStopAll();

  /// Periodic deadman refresh (>= 10 Hz recommended; foc_rover times out at 500 ms).
  void StepControl(double now_s);

  /// Read available bytes from one board; triggers StopAll() if #FAULT or link drop occurs.
  bool PollRx(std::size_t board_idx, int timeout_ms, std::string* fault_msg = nullptr);

  /// Replace all telemetry callbacks atomically (intended before I/O threads start).
  void SetTelemetryCallbacks(FocTelemetryCallbacks callbacks);

  bool is_armed() const;
  bool is_faulted() const;
  bool has_fresh_wheel_feedback(double now_s) const;
  std::array<double, 6> target_motor_rps() const;
  std::array<double, 6> measured_wheel_rad_s() const;
  double last_sync_scale() const;

 private:
  double ComputeCooperativeSyncScaleLocked(double now_s,
                                           const std::array<double, 6>& cmd_rps) const;
  std::shared_ptr<SerialIo> EnsureLink(std::size_t board_idx, std::string* error = nullptr,
                                       bool force_open = false);
  void DropLink(std::size_t board_idx, const std::shared_ptr<SerialIo>& expected = nullptr);
  bool WriteBoard(std::size_t board_idx, std::string_view text, std::string* error = nullptr,
                  bool force_open = false);
  bool WriteBoardBytes(std::size_t board_idx, const uint8_t* data, std::size_t len,
                       std::string* error = nullptr, bool force_open = false);
  /// One serialized command write (tx_mtx_ -> io_mtx_); used by ArmAll handshake frames.
  bool WriteArmCommand(std::size_t board_idx, std::string_view text, std::string* error,
                       std::uint64_t start_generation);
  bool WriteArmBytes(std::size_t board_idx, const uint8_t* data, std::size_t len,
                     std::string* error, std::uint64_t start_generation);
  bool StopRequested(std::uint64_t start_generation) const;
  bool QueryRoleLocked(std::size_t board_idx, const std::shared_ptr<SerialIo>& link,
                       std::string* error, std::uint64_t start_generation);
  bool WaitForCalOkLocked(std::size_t board_idx, const std::shared_ptr<SerialIo>& link,
                          int ch, std::string* error, std::uint64_t start_generation);

  FocBridgeParams params_;
  LinkFactory factory_;
  Clock clock_;

  mutable std::mutex state_mtx_;
  // Serializes multi-board command frames against EmergencyStopAll()/ArmAll().
  // Lock order: tx_mtx_ -> io_mtx_ -> (state_mtx_ only in helpers).
  std::mutex tx_mtx_;
  std::mutex arm_mtx_;
  std::array<std::mutex, kFocBoardCount> io_mtx_{};
  // Serializes blocking reads/parsing between PollRx and ArmAll's handshake.
  std::array<std::mutex, kFocBoardCount> rx_mtx_{};
  std::array<std::shared_ptr<SerialIo>, kFocBoardCount> links_{};
  std::array<bool, kFocBoardCount> opening_{};
  std::array<double, kFocBoardCount> next_open_attempt_s_{};
  std::array<std::string, kFocBoardCount> rx_buffers_{};
  std::array<sl_proto::StreamDecoder, kFocBoardCount> bin_decoders_{};
  std::array<std::atomic<uint8_t>, kFocBoardCount> bin_tx_seq_{};

  bool armed_ = false;
  bool faulted_ = false;
  // Incremented by every emergency stop; in-flight command batches compare it before committing.
  std::uint64_t stop_generation_ = 0;
  double armed_at_s_ = 0.0;
  double last_cmd_time_s_ = 0.0;
  std::array<double, 6> target_motor_rps_{};
  std::array<double, 6> last_target_rps_{};
  std::array<double, 6> last_sent_rps_{};
  bool has_last_sent_rps_ = false;
  double sync_accel_hold_until_s_ = 0.0;
  std::array<double, 6> measured_motor_rps_{};
  std::array<double, 6> last_rx_time_s_{};
  std::array<bool, 6> has_rx_sample_{};
  std::array<bool, 6> wheel_resyncing_{};
  double last_sync_scale_ = 1.0;
  std::shared_ptr<const FocTelemetryCallbacks> telemetry_callbacks_;
};

}  // namespace umeonigiri_serial_bridge
