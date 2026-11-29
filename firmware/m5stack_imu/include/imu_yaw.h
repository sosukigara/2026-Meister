#pragma once

#include <stdint.h>

#include "imu_sampling.h"

namespace meister_imu {

// ジャイロ角速度を台形積分して yaw [deg] を求める。
// ロール/ピッチはジャイロ＋加速度の相補フィルタで推定し、加減速時の傾き誤補正を抑える。
class YawTracker {
 public:
  void Reset();                        // yaw と時刻のみリセット（bias は維持）
  void SetBias(const float gyro[3]);
  void BiasSample(const float gyro[3]);
  void FinishBias();
  void Update(const RawImu& raw);
  // ミリ秒で刻みを与えるテスト用オーバーロード。
  void Update(const RawImu& raw, uint32_t now_ms) {
    RawImu copy = raw;
    copy.timestamp_us = now_ms * 1000u;
    Update(copy);
  }

  float yaw_deg() const { return static_cast<float>(yaw_deg_); }
  float yaw_rate_deg() const { return yaw_rate_; }
  float roll_rad() const { return last_roll_; }
  float pitch_rad() const { return last_pitch_; }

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
  bool has_last_ = false;
};

}  // namespace meister_imu
