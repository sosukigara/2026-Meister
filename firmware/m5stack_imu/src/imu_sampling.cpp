#include "imu_sampling.h"

#include <climits>
#include <cmath>

#include "imu_config.h"

namespace meister_imu {
namespace {

int16_t ToFixed(float value, float scale, bool* clamped) {
  if (!std::isfinite(value)) {
    *clamped = true;
    return 0;
  }
  // float has 24-bit mantissa (exact for all int16_t in [-32768, 32767]); avoids soft-FP64 on RV32IMAFC.
  const float scaled = value * scale;
  if (!std::isfinite(scaled)) {
    *clamped = true;
    return scaled > 0.0f ? INT16_MAX : INT16_MIN;
  }
  if (scaled > static_cast<float>(INT16_MAX)) {
    *clamped = true;
    return INT16_MAX;
  }
  if (scaled < static_cast<float>(INT16_MIN)) {
    *clamped = true;
    return INT16_MIN;
  }
  const int32_t rounded = static_cast<int32_t>(
      scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
  if (rounded > INT16_MAX) {
    *clamped = true;
    return INT16_MAX;
  }
  if (rounded < INT16_MIN) {
    *clamped = true;
    return INT16_MIN;
  }
  return static_cast<int16_t>(rounded);
}

}  // namespace

void ConvertSample(const RawImu& raw, protocol::Sample* out) {
  if (out == nullptr) {
    return;
  }
  out->timestamp_ms = raw.timestamp_ms;
  out->yaw_centideg = 0;

  bool clamped = false;
  for (size_t i = 0; i < 3; ++i) {
    if (raw.present) {
      out->accel[i] = ToFixed(raw.accel[i], config::kAccelScale, &clamped);
      out->gyro[i] = ToFixed(raw.gyro[i], config::kGyroScale, &clamped);
    } else {
      out->accel[i] = 0;
      out->gyro[i] = 0;
    }
  }

  out->status = (clamped ? protocol::kClamped : 0) |
                (raw.present ? 0 : protocol::kImuMissing);
}

Attitude EstimateAttitude(const RawImu& raw) {
  Attitude attitude;
  if (!raw.present || !std::isfinite(raw.accel[0]) ||
      !std::isfinite(raw.accel[1]) || !std::isfinite(raw.accel[2])) {
    return attitude;
  }

  const float ax = raw.accel[0];
  const float ay = raw.accel[1];
  const float az = raw.accel[2];
  attitude.roll_deg = std::atan2(ay, az) * config::kRadToDeg;
  attitude.pitch_deg =
      std::atan2(-ax, std::sqrt(ay * ay + az * az)) * config::kRadToDeg;
  return attitude;
}

}  // namespace meister_imu
