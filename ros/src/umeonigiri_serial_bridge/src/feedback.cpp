#include "umeonigiri_serial_bridge/serial_io.hpp"

#include <cmath>
#include <sstream>

namespace umeonigiri_serial_bridge {
namespace {

std::string ToHex2(uint8_t v) {
  static const char kDigits[] = "0123456789ABCDEF";
  std::string out(2, '0');
  out[0] = kDigits[(v >> 4) & 0x0F];
  out[1] = kDigits[v & 0x0F];
  return out;
}

}  // namespace

std::string Feedback::Describe() const {
  std::ostringstream os;
  os << "seq=" << static_cast<unsigned>(seq) << " state=0x" << ToHex2(state)
     << " error=0x" << ToHex2(error_flags) << " estop=" << static_cast<unsigned>(estop_reason)
     << " last_rx_seq=" << static_cast<unsigned>(last_rx_seq)
     << " crc_err=" << rx_crc_err << " bus_err=" << bus_err_cnt
     << " uptime_ms=" << uptime_ms;
  return os.str();
}

ImuReport DecodeImuFrame(const meister::proto::Frame& frame) {
  ImuReport imu;
  if (frame.type != meister::proto::kFbImu) {
    return imu;
  }
  imu.yaw_tenths = meister::proto::FrameGetInt16(frame, 0);
  imu.calib = meister::proto::FrameGetU8(frame, 2);
  imu.roll_tenths = meister::proto::FrameGetInt16(frame, 3);
  imu.pitch_tenths = meister::proto::FrameGetInt16(frame, 5);
  return imu;
}

ArmFeedback DecodeArmFeedbackFrame(const meister::proto::Frame& frame) {
  ArmFeedback fb;
  if (frame.type != meister::proto::kFbArmAngle) {
    return fb;
  }
  for (std::size_t i = 0; i < fb.angles_tenths.size(); ++i) {
    fb.angles_tenths[i] = meister::proto::FrameGetInt16(frame, i * sizeof(int16_t));
  }
  return fb;
}

YawQuat YawTenthsToQuat(int16_t yaw_tenths) {
  // 0.1 deg -> rad, half-angle for yaw-only quaternion
  const double half = static_cast<double>(yaw_tenths) * M_PI / 3600.0;
  return YawQuat{std::sin(half), std::cos(half)};
}

SteerFeedback DecodeSteerFeedbackFrame(const meister::proto::Frame& frame) {
  SteerFeedback fb;
  if (frame.type != meister::proto::kFbSteerAngle) {
    return fb;
  }
  for (std::size_t i = 0; i < fb.angles_tenths.size(); ++i) {
    fb.angles_tenths[i] = meister::proto::FrameGetInt16(frame, i * sizeof(int16_t));
  }
  return fb;
}

ServoHealth DecodeServoHealthFrame(const meister::proto::Frame& frame) {
  ServoHealth h;
  if (frame.type != meister::proto::kFbServoHealth) {
    return h;
  }
  h.servo_id = meister::proto::FrameGetU8(frame, 0);
  h.pos_tenths = meister::proto::FrameGetInt16(frame, 1);
  h.load_permille = meister::proto::FrameGetInt16(frame, 3);
  h.volt_dv = meister::proto::FrameGetU8(frame, 5);
  h.temp_c = meister::proto::FrameGetU8(frame, 6);
  h.hw_error = meister::proto::FrameGetU8(frame, 7);
  return h;
}

Feedback DecodeStateFrame(const meister::proto::Frame& frame) {
  Feedback fb;
  if (frame.type != meister::proto::kFbState) {
    return fb;
  }
  fb.seq = frame.seq;
  fb.has_encoders = false;  // v2 kFbState has state/error diagnostics only, no encoders.
  fb.state = meister::proto::FrameGetU8(frame, 0);
  fb.error_flags = meister::proto::FrameGetU8(frame, 1);
  fb.estop_reason = meister::proto::FrameGetU8(frame, 2);
  fb.last_rx_seq = meister::proto::FrameGetU8(frame, 3);
  fb.rx_crc_err = meister::proto::FrameGetU16(frame, 4);
  fb.bus_err_cnt = meister::proto::FrameGetU16(frame, 6);
  fb.uptime_ms = meister::proto::FrameGetU32(frame, 8);
  return fb;
}

}  // namespace umeonigiri_serial_bridge
