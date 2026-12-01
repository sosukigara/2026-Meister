#include "umeonigiri_serial_bridge/m5stack_imu_parser.hpp"

#include <cmath>

namespace umeonigiri_serial_bridge {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravityMps2 = 9.80665;

}  // namespace

void M5ImuStreamParser::Feed(const uint8_t* data, std::size_t len,
                             std::vector<meister_imu::protocol::Sample>* out) {
  if (!data || len == 0) {
    return;
  }
  buf_.insert(buf_.end(), data, data + len);

  while (buf_.size() >= meister_imu::protocol::kFrameSize) {
    if (buf_[0] != meister_imu::protocol::kHeader ||
        buf_[1] != meister_imu::protocol::kTypeImu6Axis) {
      buf_.erase(buf_.begin());
      ++dropped_bytes_;
      continue;
    }

    meister_imu::protocol::Sample sample;
    if (meister_imu::protocol::DecodeFrame(buf_.data(), meister_imu::protocol::kFrameSize,
                                           &sample)) {
      if (out) {
        out->push_back(sample);
      }
      buf_.erase(buf_.begin(), buf_.begin() + meister_imu::protocol::kFrameSize);
    } else {
      // Checksum failed: advance by 1 byte to resync on next 0xA5 0x84 header.
      buf_.erase(buf_.begin());
      ++dropped_bytes_;
    }
  }
}

ImuYawQuat CentiDegYawToQuat(uint16_t yaw_centideg) noexcept {
  const double yaw_rad = (static_cast<double>(yaw_centideg) * 0.01) * (kPi / 180.0);
  const double half = 0.5 * yaw_rad;
  return ImuYawQuat{std::sin(half), std::cos(half)};
}

double MilliGToMps2(int16_t milli_g) noexcept {
  return static_cast<double>(milli_g) * 0.001 * kGravityMps2;
}

double CentiDegPerSecToRadPerSec(int16_t centi_dps) noexcept {
  return (static_cast<double>(centi_dps) * 0.01) * (kPi / 180.0);
}

}  // namespace umeonigiri_serial_bridge
