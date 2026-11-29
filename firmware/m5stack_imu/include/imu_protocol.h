#pragma once

#include <stddef.h>
#include <stdint.h>

namespace meister_imu {
namespace protocol {

constexpr uint8_t kHeader = 0xA5;
constexpr uint8_t kTypeImu6Axis = 0x84;
constexpr size_t kPayloadSize = 19;  // timestamp(4) + accel(6) + gyro(6) + yaw(2) + status(1)
constexpr size_t kFrameSize = 1 + 1 + kPayloadSize + 1;

enum StatusBits : uint8_t {
  kClamped = 0x01,
  kImuMissing = 0x02
};

struct Sample {
  uint32_t timestamp_ms = 0;
  int16_t accel[3] = {0, 0, 0};  // milli-G
  int16_t gyro[3] = {0, 0, 0};   // centi-deg/s
  uint16_t yaw_centideg = 0;     // 0..36000 (0.01 deg)
  uint8_t status = 0;
};

uint8_t ComputeChecksum(const uint8_t* data, size_t len);

// Valid frame has XOR of all bytes == 0.
bool CheckFrame(const uint8_t* frame, size_t len);

size_t EncodeFrame(uint8_t* buf, size_t cap, const Sample& sample);
bool DecodeFrame(const uint8_t* data, size_t len, Sample* out);

}  // namespace protocol
}  // namespace meister_imu
