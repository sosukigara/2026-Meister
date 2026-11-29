#include "imu_yaw.h"

#include <cmath>

#include "imu_config.h"

namespace meister_imu {
namespace {

constexpr uint32_t kMaxBiasSamples = 4096;

}  // namespace

void YawTracker::Reset() {
  yaw_deg_ = 0.0;
  yaw_rate_ = 0.0f;
  prev_yaw_rate_ = 0.0f;
  has_prev_rate_ = false;
  last_us_ = 0;
  has_last_ = false;
}

void YawTracker::SetBias(const float gyro[3]) {
  for (size_t i = 0; i < 3; ++i) {
    bias_[i] = gyro[i];
  }
}

void YawTracker::BiasSample(const float gyro[3]) {
  if (bias_samples_ >= kMaxBiasSamples) {
    return;
  }
  for (size_t i = 0; i < 3; ++i) {
    bias_sum_[i] += static_cast<double>(gyro[i]);
  }
  ++bias_samples_;
}

void YawTracker::FinishBias() {
  if (bias_samples_ == 0) {
    return;
  }
  for (size_t i = 0; i < 3; ++i) {
    bias_[i] = static_cast<float>(bias_sum_[i] / static_cast<double>(bias_samples_));
    bias_sum_[i] = 0.0;
  }
  bias_samples_ = 0;
}

void YawTracker::Update(const RawImu& raw) {
  if (!raw.present) {
    return;
  }
  const uint32_t now_us = raw.timestamp_us;
  if (!has_last_) {
    last_us_ = now_us;
    has_last_ = true;
    return;
  }

  const uint32_t elapsed_us = now_us - last_us_;
  last_us_ = now_us;
  if (elapsed_us == 0) {
    return;
  }
  float dt = static_cast<float>(elapsed_us) / 1000000.0f;
  if (dt > config::kYawMaxDtS) {
    dt = config::kYawMaxDtS;
  }

  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(raw.accel[i]) || !std::isfinite(raw.gyro[i])) {
      return;
    }
  }

  for (size_t i = 0; i < 3; ++i) {
    if (!filtered_ready_) {
      filtered_accel_[i] = raw.accel[i];
      filtered_gyro_[i] = raw.gyro[i];
    } else {
      filtered_accel_[i] += config::kYawAccelLowpassAlpha *
                            (raw.accel[i] - filtered_accel_[i]);
      filtered_gyro_[i] += config::kYawGyroLowpassAlpha *
                           (raw.gyro[i] - filtered_gyro_[i]);
    }
  }
  filtered_ready_ = true;

  const float ax = filtered_accel_[0];
  const float ay = filtered_accel_[1];
  const float az = filtered_accel_[2];
  const float gx = filtered_gyro_[0] - bias_[0];
  const float gy = filtered_gyro_[1] - bias_[1];
  const float gz = filtered_gyro_[2] - bias_[2];

  // ZUPT 静止判定は必ずバイアス差し引き後の角速度で行う。
  // 生値で判定すると、温度ドリフトで零点が 2 deg/s を超えた瞬間に ZUPT が永久に発火しなくなる。
  const float magnitude = std::sqrt(ax * ax + ay * ay + az * az);
  const bool still =
      std::fabs(magnitude - 1.0f) < 0.05f &&
      std::fabs(gx) < config::kYawStillGyroThreshold &&
      std::fabs(gy) < config::kYawStillGyroThreshold &&
      std::fabs(gz) < config::kYawStillGyroThreshold;

  if (still) {
    for (size_t i = 0; i < 3; ++i) {
      bias_[i] += config::kYawBiasAdaptRate * (filtered_gyro_[i] - bias_[i]);
    }
    yaw_rate_ = 0.0f;
    prev_yaw_rate_ = 0.0f;
    has_prev_rate_ = true;
    return;
  }

  // ロール/ピッチはジャイロ予測＋加速度相補フィルタで更新し、加減速時の傾き誤補正を抑える。
  const bool accel_valid =
      std::fabs(magnitude - 1.0f) <= config::kYawAccelValidTolerance;
  if (!tilt_initialized_) {
    if (accel_valid) {
      last_roll_ = std::atan2(ay, az);
      last_pitch_ = std::atan2(-ax, std::sqrt(ay * ay + az * az));
      tilt_initialized_ = true;
    }
  } else {
    float pred_roll = last_roll_ + (gx * config::kDegToRad) * dt;
    float pred_pitch = last_pitch_ + (gy * config::kDegToRad) * dt;
    if (accel_valid) {
      const float acc_roll = std::atan2(ay, az);
      const float acc_pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));
      const float a = config::kTiltComplementaryAlpha;
      pred_roll = a * pred_roll + (1.0f - a) * acc_roll;
      pred_pitch = a * pred_pitch + (1.0f - a) * acc_pitch;
    }
    last_roll_ = pred_roll;
    last_pitch_ = pred_pitch;
  }

  float cos_pitch = std::cos(last_pitch_);
  if (cos_pitch < config::kYawMinCosPitch) {
    cos_pitch = config::kYawMinCosPitch;
  }

  yaw_rate_ = (gy * std::sin(last_roll_) + gz * std::cos(last_roll_)) / cos_pitch;

  // 台形積分 + double 積算で加減速旋回時の離散化誤差と長時間丸めドリフトを抑える。
  const float avg_rate =
      has_prev_rate_ ? (0.5f * (prev_yaw_rate_ + yaw_rate_)) : yaw_rate_;
  prev_yaw_rate_ = yaw_rate_;
  has_prev_rate_ = true;

  yaw_deg_ += static_cast<double>(avg_rate) * static_cast<double>(dt);
  yaw_deg_ = std::fmod(yaw_deg_, 360.0);
  if (yaw_deg_ < 0.0) {
    yaw_deg_ += 360.0;
  }
}

}  // namespace meister_imu
