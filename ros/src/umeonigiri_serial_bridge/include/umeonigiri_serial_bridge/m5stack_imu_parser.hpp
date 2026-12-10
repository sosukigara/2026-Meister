#pragma once

#include <cstdint>
#include <vector>

#include "imu_protocol.h"

namespace umeonigiri_serial_bridge {

/// Incremental framing parser for M5Stack Tab5 BMI270 22-byte binary frames (0xA5 0x84).
class M5ImuStreamParser {
 public:
  static constexpr std::size_t kMaxBufferedBytes = 4096;

  M5ImuStreamParser() { buf_.reserve(256); }

  void Feed(const uint8_t* data, std::size_t len,
            std::vector<meister_imu::protocol::Sample>* out);

  std::size_t dropped_bytes() const noexcept { return dropped_bytes_; }

  void Clear() noexcept { buf_.clear(); }

 private:
  std::vector<uint8_t> buf_;
  std::size_t dropped_bytes_ = 0;
};

/// Convert M5Stack yaw [0..36000 centi-deg] to Z-up quaternion (z, w) assuming roll=pitch=0.
struct ImuYawQuat {
  double z = 0.0;
  double w = 1.0;
};

ImuYawQuat CentiDegYawToQuat(uint16_t yaw_centideg) noexcept;

/// Convert milli-G [10^-3 G] to m/s^2.
double MilliGToMps2(int16_t milli_g) noexcept;

/// Convert centi-deg/s [10^-2 deg/s] to rad/s.
double CentiDegPerSecToRadPerSec(int16_t centi_dps) noexcept;

}  // namespace umeonigiri_serial_bridge
