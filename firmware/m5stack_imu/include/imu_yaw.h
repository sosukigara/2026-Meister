#pragma once

#include <stdint.h>

#include "imu_sampling.h"

namespace meister_imu {

// Trapezoidal gyro integration with complementary-filter tilt compensation.
class YawTracker {
 public:
  void Reset();  // resets yaw and timestamp; preserves calibrated bias
  void ResetBiasAccum();
  void SetBias(const float gyro[3]);
  void BiasSample(const float gyro[3]);
  void FinishBias();
  void Update(const RawImu& raw);
  void Update(const RawImu& raw, uint32_t now_ms) {
    RawImu copy = raw;
    copy.timestamp_us = now_ms * 1000u;
    Update(copy);
  }

  float yaw_deg() const { return static_cast<float>(yaw_deg_); }
  float yaw_rate_deg() const { return yaw_rate_; }
  float roll_rad() const { return last_roll_; }
  float pitch_rad() const { return last_pitch_; }
  float bias(int axis) const { return (axis >= 0 && axis < 3) ? bias_[axis] : 0.0f; }

 private:
  float bias_[3] = {0.0f, 0.0f, 0.0f};
  double bias_sum_[3] = {0.0, 0.0, 0.0};
  float filtered_gyro_[3] = {0.0f, 0.0f, 0.0f};
  float filtered_accel_[3] = {0.0f, 0.0f, 0.0f};
  bool filtered_ready_ = false;
  bool tilt_initialized_ = false;
  float last_roll_ = 0.0f;
  float last_pitch_ = 0.0f;
  uint32_t bias_samples_ = 0;
  double yaw_deg_ = 0.0;
  float yaw_rate_ = 0.0f;
  float prev_yaw_rate_ = 0.0f;
  bool has_prev_rate_ = false;
  uint32_t last_us_ = 0;
  uint32_t still_accum_us_ = 0;
  uint8_t backwards_ts_count_ = 0;
  bool has_last_ = false;
};

}  // namespace meister_imu
