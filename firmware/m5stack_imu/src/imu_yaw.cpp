#include "imu_yaw.h"

#include <algorithm>
#include <cmath>

#include "imu_config.h"

namespace meister_imu {
namespace {

constexpr uint32_t kMaxBiasSamples = 4096;
constexpr float kTwoPi = 6.28318530718f;
constexpr float kMaxPitchRad = 1.50f;  // ~86 deg; keeps cos(pitch) > 0 and prevents gimbal sign flip.

float ClampPitch(float p) {
  if (p > kMaxPitchRad) {
    return kMaxPitchRad;
  }
  if (p < -kMaxPitchRad) {
    return -kMaxPitchRad;
  }
  return p;
}

}  // namespace

void YawTracker::Reset() {
  yaw_deg_ = 0.0;
  yaw_rate_ = 0.0f;
  prev_yaw_rate_ = 0.0f;
  has_prev_rate_ = false;
  last_us_ = 0;
  has_last_ = false;
  filtered_ready_ = false;
  tilt_initialized_ = false;
  last_roll_ = 0.0f;
  last_pitch_ = 0.0f;
  bias_samples_ = 0;
  still_accum_us_ = 0;
  for (size_t i = 0; i < 3; ++i) {
    bias_sum_[i] = 0.0;
    filtered_accel_[i] = 0.0f;
    filtered_gyro_[i] = 0.0f;
  }
}

void YawTracker::SetBias(const float gyro[3]) {
  if (gyro == nullptr) {
    return;
  }
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(gyro[i])) {
      return;
    }
  }
  for (size_t i = 0; i < 3; ++i) {
    bias_[i] = gyro[i];
  }
}

void YawTracker::ResetBiasAccum() {
  for (size_t i = 0; i < 3; ++i) {
    bias_sum_[i] = 0.0;
  }
  bias_samples_ = 0;
}

void YawTracker::BiasSample(const float gyro[3]) {
  if (gyro == nullptr || bias_samples_ >= kMaxBiasSamples) {
    return;
  }
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(gyro[i])) {
      return;
    }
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
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(raw.accel[i]) || !std::isfinite(raw.gyro[i])) {
      has_prev_rate_ = false;
      return;
    }
  }
  const uint32_t now_us = raw.timestamp_us;
  if (!has_last_) {
    last_us_ = now_us;
    has_last_ = true;
    return;
  }

  const uint32_t elapsed_us = now_us - last_us_;
  if (elapsed_us == 0 || elapsed_us > 0x80000000u) {
    // Reject zero or backwards timestamp jumps without integrating bogus dt.
    // Re-sync last_us_ if backwards jumps persist (e.g. after a one-off future glitch).
    if (elapsed_us > 0x80000000u) {
      has_prev_rate_ = false;
      if (++backwards_ts_count_ >= 5u) {
        last_us_ = now_us;
        backwards_ts_count_ = 0;
      }
    }
    return;
  }
  backwards_ts_count_ = 0;
  last_us_ = now_us;
  float dt = static_cast<float>(elapsed_us) / 1000000.0f;
  if (dt > config::kYawMaxDtS) {
    dt = config::kYawMaxDtS;
    has_prev_rate_ = false;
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

  // Compare bias-corrected gyro against ZUPT threshold so thermal drift >2 deg/s doesn't inhibit ZUPT.
  const float magnitude = std::hypot(ax, std::hypot(ay, az));
  const bool still =
      std::fabs(magnitude - 1.0f) < 0.05f &&
      std::fabs(gx) < config::kYawStillGyroThreshold &&
      std::fabs(gy) < config::kYawStillGyroThreshold &&
      std::fabs(gz) < config::kYawStillGyroThreshold;

  const bool accel_valid =
      std::fabs(magnitude - 1.0f) <= config::kYawAccelValidTolerance;

  if (still) {
    still_accum_us_ += (elapsed_us > 1000000u) ? 1000000u : elapsed_us;
    if (still_accum_us_ >= config::kYawStillHoldUs) {
      for (size_t i = 0; i < 3; ++i) {
        bias_[i] += config::kYawBiasAdaptRate * (filtered_gyro_[i] - bias_[i]);
      }
    }
    // Keep roll/pitch initialized and converged while stationary (cleanest gravity observation).
    if (accel_valid) {
      const float acc_roll = std::atan2(ay, az);
      const float acc_pitch = ClampPitch(std::atan2(-ax, std::hypot(ay, az)));
      if (!tilt_initialized_) {
        last_roll_ = acc_roll;
        last_pitch_ = acc_pitch;
        tilt_initialized_ = true;
      } else {
        const float a = config::kTiltComplementaryAlpha;
        const float roll_err = std::remainder(acc_roll - last_roll_, kTwoPi);
        last_roll_ = std::remainder(last_roll_ + (1.0f - a) * roll_err, kTwoPi);
        last_pitch_ = ClampPitch(a * last_pitch_ + (1.0f - a) * acc_pitch);
      }
    }
    yaw_rate_ = 0.0f;
    prev_yaw_rate_ = 0.0f;
    has_prev_rate_ = true;
    return;
  }
  still_accum_us_ = 0;

  if (!tilt_initialized_) {
    if (accel_valid) {
      last_roll_ = std::atan2(ay, az);
      last_pitch_ = ClampPitch(std::atan2(-ax, std::hypot(ay, az)));
      tilt_initialized_ = true;
    }
  } else {
    // Full ZYX Euler-rate Jacobian prevents slope-turning roll/pitch coupling error.
    const float sr_prev = std::sin(last_roll_);
    const float cr_prev = std::cos(last_roll_);
    const float cp_safe = std::max(std::cos(last_pitch_), config::kYawMinCosPitch);
    const float tan_pitch = std::sin(last_pitch_) / cp_safe;
    const float gx_r = gx * config::kDegToRad;
    const float gy_r = gy * config::kDegToRad;
    const float gz_r = gz * config::kDegToRad;
    float pred_roll = std::remainder(
        last_roll_ + (gx_r + (gy_r * sr_prev + gz_r * cr_prev) * tan_pitch) * dt, kTwoPi);
    float pred_pitch = ClampPitch(last_pitch_ + (gy_r * cr_prev - gz_r * sr_prev) * dt);
    if (accel_valid) {
      const float acc_roll = std::atan2(ay, az);
      const float acc_pitch = ClampPitch(std::atan2(-ax, std::hypot(ay, az)));
      const float a = config::kTiltComplementaryAlpha;
      const float roll_err = std::remainder(acc_roll - pred_roll, kTwoPi);
      pred_roll = std::remainder(pred_roll + (1.0f - a) * roll_err, kTwoPi);
      pred_pitch = ClampPitch(a * pred_pitch + (1.0f - a) * acc_pitch);
    }
    last_roll_ = pred_roll;
    last_pitch_ = pred_pitch;
  }

  float cos_pitch = std::cos(last_pitch_);
  if (cos_pitch < config::kYawMinCosPitch) {
    cos_pitch = config::kYawMinCosPitch;
  }

  const float next_yaw_rate =
      (gy * std::sin(last_roll_) + gz * std::cos(last_roll_)) / cos_pitch;
  if (!std::isfinite(next_yaw_rate)) {
    yaw_rate_ = 0.0f;
    has_prev_rate_ = false;
    return;
  }
  yaw_rate_ = next_yaw_rate;

  const float avg_rate =
      has_prev_rate_ ? (0.5f * (prev_yaw_rate_ + yaw_rate_)) : yaw_rate_;
  if (!std::isfinite(avg_rate)) {
    has_prev_rate_ = false;
    return;
  }
  prev_yaw_rate_ = yaw_rate_;
  has_prev_rate_ = true;

  const double next_yaw = yaw_deg_ + static_cast<double>(avg_rate) * static_cast<double>(dt);
  if (!std::isfinite(next_yaw)) {
    return;
  }
  yaw_deg_ = std::fmod(next_yaw, 360.0);
  if (yaw_deg_ < 0.0) {
    yaw_deg_ += 360.0;
  }
  if (yaw_deg_ == 0.0) {
    yaw_deg_ = 0.0;
  }
}

}  // namespace meister_imu
