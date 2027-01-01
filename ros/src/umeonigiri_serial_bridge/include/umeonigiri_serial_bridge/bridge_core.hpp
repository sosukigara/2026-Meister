#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "umeonigiri_serial_bridge/frames.hpp"
#include "umeonigiri_serial_bridge/kinematics.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace umeonigiri_serial_bridge {

struct BridgeParams {
  std::string serial_port = kDefaultPort;
  int baud = kDefaultBaud;
  TwistKinematics kinematics;
  double cmd_timeout_s = 0.5;
};

struct WatchdogVerdict {
  bool send_stop = false;
  /// True on transition into arm idle (for one-shot warning).
  bool arm_idle_started = false;
};

class BridgeCore {
 public:
  using LinkFactory = std::function<std::shared_ptr<SerialIo>(const std::string&, int)>;

  /// Monotonic clock [s], injected for deterministic testing.
  using Clock = std::function<double()>;

  BridgeCore(BridgeParams params, LinkFactory factory, Clock clock);

  void OnCmdVel(double vx, double wz);

  /// Joint angles [0.1 deg]; returns false without sending if channel count mismatches.
  bool OnArmJoint(const std::vector<int16_t>& angles);

  void OnGripper(uint8_t cmd);

  /// Rocker-bogie 4-axis angles [0.1 deg]: [rocker_left, rocker_right, bogie_left, bogie_right].
  void OnRocker(const RockerArray& angles);

  void SendStop();

  /// Returns true when the E-STOP frame was written to an active link.
  bool SendEstop(bool engage, uint8_t sourceMask = meister::proto::kEstopSourceOperator,
                 uint8_t* sent_seq = nullptr);
  void SendHeartbeat(uint32_t uptimeMs, bool armedRequest = false);

  WatchdogVerdict OnWatchdog(double now_s);

  /// Read and decode available RX bytes (returns false if link is down).
  bool RxOnce(std::vector<Feedback>* states, std::vector<uint8_t>* fb_errors,
              int timeout_ms, std::vector<ImuReport>* imus = nullptr,
              std::vector<ArmFeedback>* arm_fbs = nullptr,
              std::vector<SteerFeedback>* steer_fbs = nullptr,
              std::vector<ServoHealth>* servo_healths = nullptr);

  /// Return active link or nullptr; error is populated only on failed open attempts.
  std::shared_ptr<SerialIo> CurrentLink(std::string* error = nullptr);

  /// True while a serial link is open (no open attempt is made).
  bool IsLinkOpen();

  /// Quarantine failed link until reopen (avoids ~SerialPort() throwing in noexcept destructor).
  void DropLink();

  /// Quarantine only if expected is still the active link (prevents stale threads dropping a reconnected link).
  void DropLinkIfActive(const std::shared_ptr<SerialIo>& expected);

 private:
  /// Caller must hold tx_mutex_. Returns true when bytes were written to an active link.
  bool WriteBytesLocked(const uint8_t* data, std::size_t len);

  BridgeParams params_;
  LinkFactory factory_;
  Clock clock_;
  std::mutex tx_mutex_;
  std::mutex link_mutex_;
  std::mutex rx_mutex_;
  std::shared_ptr<SerialIo> link_;
  bool opening_ = false;
  double next_open_attempt_s_ = 0.0;
  StreamFrameParser parser_;
  std::vector<meister::proto::Frame> rx_frames_scratch_;
  double last_cmd_time_s_ = 0.0;
  double last_arm_time_s_ = 0.0;
  bool zero_sent_ = false;
  bool arm_idle_logged_ = false;
  uint8_t tx_seq_ = 0;

  uint8_t NextSeq() { return tx_seq_++; }
};

/// Convert serial I/O exceptions into link quarantine; returns error string or empty on success.
std::string RunSerialOp(BridgeCore& core, const std::function<void()>& op);

}  // namespace umeonigiri_serial_bridge
