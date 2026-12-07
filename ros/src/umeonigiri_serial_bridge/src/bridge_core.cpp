#include "umeonigiri_serial_bridge/bridge_core.hpp"

#include "umeonigiri_serial_bridge/frames.hpp"

namespace umeonigiri_serial_bridge {

namespace proto = meister::proto;

namespace {
constexpr std::size_t kRxBufBytes = 256;
constexpr double kReopenIntervalS = 2.0;  // [s]

/// Keep broken libserial ports alive until exit; ~SerialPort() throws in noexcept destructor on hangup.
std::vector<std::shared_ptr<SerialIo>>& QuarantinedLinks() {
  static auto* links = new std::vector<std::shared_ptr<SerialIo>>();
  return *links;
}

std::mutex& QuarantineMutex() {
  static auto* mutex = new std::mutex();
  return *mutex;
}

}  // namespace

BridgeCore::BridgeCore(BridgeParams params, LinkFactory factory, Clock clock)
    : params_(std::move(params)),
      factory_(std::move(factory)),
      clock_(std::move(clock)),
      last_cmd_time_s_(clock_()),
      last_arm_time_s_(clock_()) {}

std::shared_ptr<SerialIo> BridgeCore::CurrentLink(std::string* error) {
  std::lock_guard<std::mutex> lock(link_mutex_);
  if (link_) {
    return link_;
  }
  const double now = clock_();
  if (now < next_open_attempt_s_) {
    return nullptr;
  }
  next_open_attempt_s_ = now + kReopenIntervalS;
  try {
    link_ = factory_(params_.serial_port, params_.baud);
  } catch (const std::exception& e) {
    if (error) {
      *error = e.what();
    }
    return nullptr;
  }
  if (!link_ && error) {
    *error = "factory returned no link";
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
  if (!broken) {
    return;
  }
  std::lock_guard<std::mutex> lock(QuarantineMutex());
  QuarantinedLinks().push_back(std::move(broken));
}

bool BridgeCore::WriteJoined(const std::vector<uint8_t>& bytes) {
  const std::shared_ptr<SerialIo> link = CurrentLink();
  if (!link) {
    return false;
  }
  link->Write(bytes.data(), bytes.size());
  link->Flush();
  return true;
}

bool BridgeCore::WriteFramesLocked(const std::vector<std::vector<uint8_t>>& frames) {
  std::vector<uint8_t> joined;
  for (const auto& f : frames) {
    joined.insert(joined.end(), f.begin(), f.end());
  }
  return WriteJoined(joined);
}

void BridgeCore::OnCmdVel(double vx, double wz) {
  SteeringArray steer_arr{};
  VelocityArray vel_arr{};
  if (params_.kinematics.use_4ws_ackermann) {
    const SixWheelCommand sw = TwistToSixWheelActuators(vx, wz, params_.kinematics);
    steer_arr = sw.steering_tenths;
    vel_arr = sw.velocity_permille;
  } else {
    const ActuatorCommand cmd = TwistToActuators(vx, wz, params_.kinematics);
    steer_arr = Uniform<SteeringArray>(cmd.steering_tenths);
    vel_arr = Uniform<VelocityArray>(cmd.velocity_permille);
  }

  uint8_t buf[proto::kMaxFrameSize];
  std::vector<std::vector<uint8_t>> frames;
  const auto steer = EncodeSteering(buf, sizeof(buf), steer_arr);
  frames.emplace_back(buf, buf + steer);
  const auto vel = EncodeVelocity(buf, sizeof(buf), vel_arr);
  frames.emplace_back(buf, buf + vel);
  std::lock_guard<std::mutex> lock(tx_mutex_);
  WriteFramesLocked(frames);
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
  const auto n = EncodeArm(buf, sizeof(buf), arr);
  std::lock_guard<std::mutex> lock(tx_mutex_);
  WriteFramesLocked({std::vector<uint8_t>(buf, buf + n)});
  last_arm_time_s_ = clock_();
  arm_idle_logged_ = false;
  return true;
}

void BridgeCore::OnGripper(uint8_t cmd) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = EncodeGripper(buf, sizeof(buf), cmd);
  std::lock_guard<std::mutex> lock(tx_mutex_);
  WriteFramesLocked({std::vector<uint8_t>(buf, buf + n)});
}

void BridgeCore::SendStop() {
  uint8_t buf[proto::kMaxFrameSize];
  std::vector<uint8_t> joined;
  auto add = [&](std::size_t n) { joined.insert(joined.end(), buf, buf + n); };
  add(EncodeSteering(buf, sizeof(buf), Uniform<SteeringArray>(0)));
  add(EncodeVelocity(buf, sizeof(buf), Uniform<VelocityArray>(0)));
  std::lock_guard<std::mutex> lock(tx_mutex_);
  if (WriteJoined(joined)) {
    zero_sent_ = true;
  }
}

WatchdogVerdict BridgeCore::OnWatchdog(double now_s) {
  WatchdogVerdict verdict;
  std::lock_guard<std::mutex> lock(tx_mutex_);
  // Hold last arm target on timeout; CMD_ARM_ANGLE is absolute, so sending 0 would move the arm.
  if (!arm_idle_logged_ && now_s >= last_arm_time_s_ + params_.cmd_timeout_s) {
    arm_idle_logged_ = true;
    verdict.arm_idle_started = true;
  }
  if (zero_sent_ || now_s < last_cmd_time_s_ + params_.cmd_timeout_s) {
    return verdict;
  }
  uint8_t buf[proto::kMaxFrameSize];
  std::vector<uint8_t> joined;
  auto add = [&](std::size_t n) { joined.insert(joined.end(), buf, buf + n); };
  add(EncodeSteering(buf, sizeof(buf), Uniform<SteeringArray>(0)));
  add(EncodeVelocity(buf, sizeof(buf), Uniform<VelocityArray>(0)));
  if (WriteJoined(joined)) {
    zero_sent_ = true;
    verdict.send_stop = true;
  }
  return verdict;
}

bool BridgeCore::RxOnce(std::vector<Feedback>* states, std::vector<uint8_t>* fb_errors,
                        int timeout_ms, std::vector<ImuReport>* imus) {
  const std::shared_ptr<SerialIo> link = CurrentLink();
  if (!link) {
    return false;
  }
  uint8_t buf[kRxBufBytes];
  const std::size_t n = link->Read(buf, sizeof(buf), timeout_ms);
  if (n == 0) {
    return true;
  }
  std::vector<proto::Frame> frames;
  {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    parser_.Feed(buf, n, &frames);
  }
  for (const auto& frame : frames) {
    if (frame.type == proto::kFbState) {
      states->push_back(DecodeStateFrame(frame));
    } else if (frame.type == proto::kFbError) {
      fb_errors->push_back(frame.payload[0]);
    } else if (frame.type == proto::kFbImu) {
      if (imus) {
        imus->push_back(DecodeImuFrame(frame));
      }
    }
  }
  return true;
}

std::string RunSerialOp(BridgeCore& core, const std::function<void()>& op) {
  try {
    op();
    return {};
  } catch (const std::exception& e) {
    core.DropLink();
    return e.what();
  }
}

}  // namespace umeonigiri_serial_bridge
