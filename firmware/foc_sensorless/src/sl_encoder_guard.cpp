#include "sl_encoder_guard.h"

#include <cmath>

namespace {

constexpr double kCountsToRadPrecise = 6.28318530718 / 4096.0;
constexpr uint32_t kBackwardsTimeThresholdMs = 0x80000000u;

}  // namespace

namespace sl_ctrl {

bool as5600BytesValid(uint8_t hi, uint8_t lo) {
  (void)lo;
  return (hi & 0xF0u) == 0u;
}

int16_t as5600ShortestDeltaCounts(uint16_t from, uint16_t to) {
  const uint16_t f = static_cast<uint16_t>(from & 0x0FFFu);
  const uint16_t t = static_cast<uint16_t>(to & 0x0FFFu);
  int delta = static_cast<int>(t) - static_cast<int>(f);
  if (delta > 2048) {
    delta -= 4096;
  } else if (delta < -2048) {
    delta += 4096;
  }
  return static_cast<int16_t>(delta);
}

int findConsistentAngleSample(const uint16_t* samples, int count, int tolerance_counts) {
  if (!samples || count < 2) return -1;
  const int tolerance = tolerance_counts < 0 ? 0 : tolerance_counts;
  for (int i = 0; i < count; ++i) {
    for (int j = i + 1; j < count; ++j) {
      const int delta = as5600ShortestDeltaCounts(samples[i], samples[j]);
      if (delta >= -tolerance && delta <= tolerance) return j;
    }
  }
  return -1;
}

As5600Tracker::As5600Tracker(const As5600TrackerConfig& cfg)
    : cfg_(cfg), filter_(cfg.alpha, cfg.beta) {}

void As5600Tracker::seed(uint16_t raw, uint32_t now_ms) {
  prev_raw_ = static_cast<uint16_t>(raw & 0x0FFFu);
  raw_total_counts_ = static_cast<int64_t>(prev_raw_);
  zero_offset_counts_ = raw_total_counts_;
  prev_ms_ = now_ms;
  initialized_ = true;
  bootstrap_pending_ = true;
  filter_.reset(0.0f, 0.0f);
}

float As5600Tracker::angleRad() const {
  if (!initialized_) return 0.0f;
  const float unsigned_angle = static_cast<float>(
      static_cast<double>(raw_total_counts_ - zero_offset_counts_) * kCountsToRadPrecise);
  return invert_ ? -unsigned_angle : unsigned_angle;
}

void As5600Tracker::resetOdometry(uint32_t now_ms) {
  zero_offset_counts_ = raw_total_counts_;
  prev_ms_ = now_ms;
  bootstrap_pending_ = true;
  filter_.reset(0.0f, 0.0f);
}

void As5600Tracker::clearVelocity() { filter_.reset(angleRad(), 0.0f); }

void As5600Tracker::setInvert(bool inv) {
  if (invert_ == inv) return;
  if (!initialized_) {
    invert_ = inv;
    return;
  }
  const float new_angle = -angleRad();
  const float new_vel = -filter_.velocityRadS();
  invert_ = inv;
  filter_.reset(new_angle, new_vel);
}

As5600Sample As5600Tracker::update(uint16_t raw, uint32_t now_ms) {
  As5600Sample out;
  out.raw = raw;
  if (!initialized_) {
    seed(raw, now_ms);
    out.accepted = true;
    return out;
  }

  const uint32_t dt_ms_raw = static_cast<uint32_t>(now_ms - prev_ms_);
  const bool time_backwards = dt_ms_raw > kBackwardsTimeThresholdMs;
  const uint32_t dt_ms = time_backwards ? 0u : dt_ms_raw;
  const float dt_s = static_cast<float>(dt_ms) * 1e-3f;

  const int16_t delta = as5600ShortestDeltaCounts(prev_raw_, raw);
  const float max_delta = cfg_.max_counts_per_s * dt_s + cfg_.delta_slack_counts;
  if (!(std::fabs(static_cast<float>(delta)) <= max_delta)) {
    out.rejected_delta = true;
    out.angle_rad = angleRad();
    out.velocity_rad_s = velocityRadS();
    return out;
  }

  const int64_t candidate_total = raw_total_counts_ + static_cast<int64_t>(delta);
  float candidate_angle = static_cast<float>(
      static_cast<double>(candidate_total - zero_offset_counts_) * kCountsToRadPrecise);
  if (invert_) candidate_angle = -candidate_angle;

  if (!bootstrap_pending_ && !time_backwards && dt_ms > 0u) {
    const float predicted = angleRad() + filter_.velocityRadS() * clampAlphaBetaDt(dt_s);
    const float residual = candidate_angle - predicted;
    if (!std::isfinite(residual) || !(std::fabs(residual) <= cfg_.residual_gate_rad)) {
      out.rejected_residual = true;
      out.angle_rad = angleRad();
      out.velocity_rad_s = velocityRadS();
      return out;
    }
  }

  raw_total_counts_ = candidate_total;
  prev_raw_ = raw;
  prev_ms_ = now_ms;
  if (!time_backwards && dt_ms > 0u) {
    if (bootstrap_pending_) {
      const float signed_delta = invert_ ? -static_cast<float>(delta) : static_cast<float>(delta);
      const float velocity_rad_s =
          static_cast<float>(static_cast<double>(signed_delta) * kCountsToRadPrecise / dt_s);
      filter_.reset(candidate_angle, velocity_rad_s);
      bootstrap_pending_ = false;
    } else {
      filter_.update(candidate_angle, dt_s);
    }
  }
  out.accepted = true;
  out.angle_rad = angleRad();
  out.velocity_rad_s = velocityRadS();
  return out;
}

As5600Sample As5600Tracker::reseed(uint16_t raw, uint32_t now_ms) {
  As5600Sample out;
  out.raw = raw;
  if (!initialized_) {
    seed(raw, now_ms);
    out.angle_rad = 0.0f;
    out.velocity_rad_s = 0.0f;
    out.accepted = true;
    return out;
  }
  const int16_t delta = as5600ShortestDeltaCounts(prev_raw_, raw);
  raw_total_counts_ += static_cast<int64_t>(delta);
  prev_raw_ = raw;
  prev_ms_ = now_ms;
  const float angle = angleRad();
  bootstrap_pending_ = true;
  filter_.reset(angle, 0.0f);
  out.accepted = true;
  out.angle_rad = angle;
  out.velocity_rad_s = 0.0f;
  return out;
}

}  // namespace sl_ctrl
