#pragma once

#include <stdint.h>

#include "imu_protocol.h"

namespace meister_imu {

struct RawImu {
  float accel[3] = {0.0f, 0.0f, 0.0f};  // G
  float gyro[3] = {0.0f, 0.0f, 0.0f};   // deg/s
  uint32_t timestamp_ms = 0;
  uint32_t timestamp_us = 0;  // microsecond timestamp to avoid ms quantization in integration
  bool present = false;
};

struct Attitude {
  float roll_deg = 0.0f;
  float pitch_deg = 0.0f;
};

void ConvertSample(const RawImu& raw, protocol::Sample* out);

// TODO: verify axis sign convention against physical mounting.
Attitude EstimateAttitude(const RawImu& raw);

}  // namespace meister_imu
