#include "umeonigiri_serial_bridge/bridge_core.hpp"

#include <cmath>
#include <stdexcept>

#include "umeonigiri_serial_bridge/frames.hpp"

namespace umeonigiri_serial_bridge {

namespace proto = meister::proto;

namespace {
constexpr std::size_t kRxBufBytes = 256;
constexpr double kReopenIntervalS = 2.0;  // [s]

/// Marks an I/O exception whose failing link was already dropped with identity verification.
class HandledSerialIoError final : public std::runtime_error {
 public:
  explicit HandledSerialIoError(const char* what) : std::runtime_error(what) {}
};

}  // namespace

BridgeCore::BridgeCore(BridgeParams params, LinkFactory factory, Clock clock)
    : params_(std::move(params)),
      factory_(std::move(factory)),
      clock_(std::move(clock)),
      last_cmd_time_s_(clock_()),
      last_arm_time_s_(clock_()) {
  rx_frames_scratch_.reserve(16);
}

std::shared_ptr<SerialIo> BridgeCore::CurrentLink(std::string* error) {
  {
    std::lock_guard<std::mutex> lock(link_mutex_);
    if (link_) {
      return link_;
    }
    if (opening_) {
      if (error) {
        *error = "serial open already in progress";
      }
      return nullptr;
    }
    const double now = clock_();
    if (now < next_open_attempt_s_) {
      return nullptr;
    }
    next_open_attempt_s_ = now + kReopenIntervalS;
    opening_ = true;
  }
  struct OpeningResetGuard {
    std::mutex& mtx;
    bool& flag;
    ~OpeningResetGuard() {
      std::lock_guard<std::mutex> lk(mtx);
      flag = false;
    }
  } opening_guard{link_mutex_, opening_};
  std::shared_ptr<SerialIo> opened;
  try {
    opened = factory_(params_.serial_port, params_.baud);
  } catch (const std::exception& e) {
    if (error) {
      *error = e.what();
    }
    return nullptr;
  }
  if (!opened) {
    if (error) {
      *error = "factory returned no link";
    }
    return nullptr;
  }
  std::lock_guard<std::mutex> lock(link_mutex_);
  if (!link_) {
    link_ = std::move(opened);
  }
  return link_;
}

void BridgeCore::DropLink() {
  std::shared_ptr<SerialIo> broken;
  {
    std::lock_guard<std::mutex> lock(link_mutex_);
    broken = std::move(link_);
  }
  {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    parser_.Clear();
  }
  // Destroy outside locks so PosixSerialIo::~PosixSerialIo() closes fd cleanly without leaking.
  broken.reset();
}

void BridgeCore::DropLinkIfActive(const std::shared_ptr<SerialIo>& expected) {
  if (!expected) {
    return;
  }
  std::shared_ptr<SerialIo> broken;
  {
    std::lock_guard<std::mutex> lock(link_mutex_);
    if (link_ != expected) {
      return;
    }
    broken = std::move(link_);
  }
  {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    parser_.Clear();
  }
  broken.reset();
}

bool BridgeCore::WriteBytesLocked(const uint8_t* data, std::size_t len) {
  const std::shared_ptr<SerialIo> link = CurrentLink();
  if (!link) {
    return false;
  }
  try {
    link->Write(data, len);
  } catch (const std::exception& e) {
    DropLinkIfActive(link);
    throw HandledSerialIoError(e.what());
  }
  return true;
}

void BridgeCore::OnCmdVel(double vx, double wz) {
  SteeringArray steer_arr{};
  if (params_.kinematics.use_4ws_ackermann) {
    const SixWheelCommand sw = TwistToSixWheelActuators(vx, wz, params_.kinematics);
    steer_arr = sw.steering_tenths;
  } else {
    const ActuatorCommand cmd = TwistToActuators(vx, wz, params_.kinematics);
    steer_arr = Uniform<SteeringArray>(cmd.steering_tenths);
  }

  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const std::size_t steer = EncodeSteering(buf, sizeof(buf), NextSeq(), steer_arr);
  if (steer > 0) {
    WriteBytesLocked(buf, steer);
  }
  last_cmd_time_s_ = clock_();
  zero_sent_ = false;
}

bool BridgeCore::OnArmJoint(const std::vector<int16_t>& angles) {
  if (angles.size() != kArmChannels) {
    return false;
  }
  ArmArray arr{};
  for (std::size_t i = 0; i < arr.size(); ++i) {
    arr[i] = angles[i];
  }
  // Clamped at frame boundary in frames.hpp using firmware limits.
  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const auto n = EncodeArm(buf, sizeof(buf), NextSeq(), arr);
  WriteBytesLocked(buf, n);
  last_arm_time_s_ = clock_();
  arm_idle_logged_ = false;
  return true;
}

void BridgeCore::OnGripper(uint8_t cmd) {
  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const auto n = EncodeGripper(buf, sizeof(buf), NextSeq(), cmd);
  WriteBytesLocked(buf, n);
}

void BridgeCore::OnRocker(const RockerArray& angles) {
  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const auto n = EncodeRocker(buf, sizeof(buf), NextSeq(), angles);
  WriteBytesLocked(buf, n);
}

void BridgeCore::SendStop() {
  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const std::size_t steer =
      EncodeSteering(buf, sizeof(buf), NextSeq(), Uniform<SteeringArray>(0));
  if (steer > 0 && WriteBytesLocked(buf, steer)) {
    zero_sent_ = true;
  }
}

bool BridgeCore::SendEstop(bool engage, uint8_t sourceMask, uint8_t* sent_seq) {
  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const uint8_t seq = NextSeq();
  const std::size_t n = EncodeEstop(buf, sizeof(buf), seq, engage, sourceMask);
  const bool wrote = n > 0 && WriteBytesLocked(buf, n);
  if (wrote && sent_seq) {
    *sent_seq = seq;
  }
  if (wrote && engage) {
    zero_sent_ = true;
  }
  return wrote;
}

bool BridgeCore::IsLinkOpen() {
  std::lock_guard<std::mutex> lock(link_mutex_);
  return link_ != nullptr;
}

void BridgeCore::SendHeartbeat(uint32_t uptimeMs, bool armedRequest) {
  uint8_t buf[proto::kMaxFrameSize];
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const std::size_t n =
      EncodeHeartbeat(buf, sizeof(buf), NextSeq(), uptimeMs, armedRequest ? 1u : 0u);
  if (n > 0) {
    WriteBytesLocked(buf, n);
  }
}

WatchdogVerdict BridgeCore::OnWatchdog(double now_s) {
  WatchdogVerdict verdict;
  std::lock_guard<std::mutex> lock(tx_mutex_);
  const bool valid_timing =
      std::isfinite(now_s) && std::isfinite(params_.cmd_timeout_s) && params_.cmd_timeout_s > 0.0;
  // Hold last arm target on timeout; CMD_ARM_ANGLE is absolute, so sending 0 would move the arm.
  if (!arm_idle_logged_ && (!valid_timing || now_s >= last_arm_time_s_ + params_.cmd_timeout_s)) {
    arm_idle_logged_ = true;
    verdict.arm_idle_started = true;
  }
  if (zero_sent_ || (valid_timing && now_s < last_cmd_time_s_ + params_.cmd_timeout_s)) {
    return verdict;
  }
  uint8_t buf[proto::kMaxFrameSize];
  const std::size_t steer =
      EncodeSteering(buf, sizeof(buf), NextSeq(), Uniform<SteeringArray>(0));
  if (steer > 0 && WriteBytesLocked(buf, steer)) {
    zero_sent_ = true;
    verdict.send_stop = true;
  }
  return verdict;
}

bool BridgeCore::RxOnce(std::vector<Feedback>* states, std::vector<uint8_t>* fb_errors,
                        int timeout_ms, std::vector<ImuReport>* imus,
                        std::vector<ArmFeedback>* arm_fbs,
                        std::vector<SteerFeedback>* steer_fbs,
                        std::vector<ServoHealth>* servo_healths) {
  const std::shared_ptr<SerialIo> link = CurrentLink();
  if (!link) {
    return false;
  }
  uint8_t buf[kRxBufBytes];
  std::size_t n = 0;
  try {
    n = link->Read(buf, sizeof(buf), timeout_ms);
  } catch (const std::exception& e) {
    DropLinkIfActive(link);
    throw HandledSerialIoError(e.what());
  }
  if (n == 0) {
    return true;
  }
  // Discard bytes read from a link that was already dropped/replaced while Read() blocked.
  {
    std::lock_guard<std::mutex> link_lock(link_mutex_);
    if (link_ != link) {
      return false;
    }
  }
  std::lock_guard<std::mutex> lock(rx_mutex_);
  rx_frames_scratch_.clear();
  parser_.Feed(buf, n, &rx_frames_scratch_);
  for (const auto& frame : rx_frames_scratch_) {
    if (frame.type == proto::kFbState) {
      if (states) {
        states->push_back(DecodeStateFrame(frame));
      }
    } else if (frame.type == proto::kFbError) {
      if (fb_errors) {
        fb_errors->push_back(frame.payload[0]);
      }
    } else if (frame.type == proto::kFbImu) {
      if (imus) {
        imus->push_back(DecodeImuFrame(frame));
      }
    } else if (frame.type == proto::kFbArmAngle) {
      if (arm_fbs) {
        arm_fbs->push_back(DecodeArmFeedbackFrame(frame));
      }
    } else if (frame.type == proto::kFbSteerAngle) {
      if (steer_fbs) {
        steer_fbs->push_back(DecodeSteerFeedbackFrame(frame));
      }
    } else if (frame.type == proto::kFbServoHealth) {
      if (servo_healths) {
        servo_healths->push_back(DecodeServoHealthFrame(frame));
      }
    }
  }
  return true;
}

std::string RunSerialOp(BridgeCore& core, const std::function<void()>& op) {
  try {
    op();
    return {};
  } catch (const HandledSerialIoError& e) {
    return e.what();
  } catch (const std::exception& e) {
    core.DropLink();
    return e.what();
  }
}

}  // namespace umeonigiri_serial_bridge
