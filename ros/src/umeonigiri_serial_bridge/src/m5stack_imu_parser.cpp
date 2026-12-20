#include "umeonigiri_serial_bridge/m5stack_imu_parser.hpp"

#include <algorithm>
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

  // Process in bounded chunks so malformed bursts cannot grow buf_ without bound.
  // Retain any partial frame at the tail instead of clearing the whole buffer.
  std::size_t offset = 0;
  while (offset < len) {
    if (buf_.size() > kMaxBufferedBytes) {
      const std::size_t excess = buf_.size() - kMaxBufferedBytes;
      dropped_bytes_ += excess;
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(excess));
    }
    if (buf_.size() >= kMaxBufferedBytes) {
      // Defensive progress guarantee if the buffer has no room left for new bytes.
      ++dropped_bytes_;
      buf_.erase(buf_.begin());
    }
    const std::size_t room = kMaxBufferedBytes - buf_.size();
    const std::size_t chunk = std::min(len - offset, room);
    buf_.insert(buf_.end(), data + offset, data + offset + chunk);
    offset += chunk;

    // O(N) single-pass cursor scan with one tail compaction.
    std::size_t pos = 0;
    const std::size_t total = buf_.size();
    while (pos < total) {
      if (buf_[pos] != meister_imu::protocol::kHeader) {
        ++pos;
        ++dropped_bytes_;
        continue;
      }
      const std::size_t avail = total - pos;
      if (avail < 2) {
        break;
      }
      if (buf_[pos + 1] != meister_imu::protocol::kTypeImu6Axis) {
        ++pos;
        ++dropped_bytes_;
        continue;
      }
      if (avail < meister_imu::protocol::kFrameSize) {
        break;
      }

      meister_imu::protocol::Sample sample;
      if (meister_imu::protocol::DecodeFrame(buf_.data() + pos, meister_imu::protocol::kFrameSize,
                                             &sample)) {
        if (out) {
          out->push_back(sample);
        }
        pos += meister_imu::protocol::kFrameSize;
      } else {
        // Checksum failed: advance by 1 byte to resync on next 0xA5 0x84 header.
        ++pos;
        ++dropped_bytes_;
      }
    }
    if (pos > 0) {
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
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
