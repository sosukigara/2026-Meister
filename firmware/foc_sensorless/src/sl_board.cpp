#include "sl_board.h"

#include "sl_config.h"

namespace {

constexpr float kCountsToRad = 6.28318530718f / 4096.0f;
constexpr int kWrapHalfCounts = 2048;

}  // namespace

SlBoard::SlBoard(int i2c_bus, int sda_pin, int scl_pin)
    : i2c_(i2c_bus),
      sda_pin_(sda_pin),
      scl_pin_(scl_pin),
      invert_wheel_(sl_cfg::kInvertWheelEncoderDefault),
      vel_filter_(sl_cfg::kAs5600Alpha, sl_cfg::kAs5600Beta) {}

void SlBoard::begin() {
  i2c_.begin(sda_pin_, scl_pin_, sl_cfg::kI2cClockHz);
  i2c_.setTimeOut(5);  // Keep I2C NACK/bus-glitch stalls short relative to FOC loop
  as5600_ok_ = setAs5600FastMode();
  if (as5600_ok_) {
    uint16_t raw = 0;
    if (readRawAngle(raw)) {
      last_raw_ = raw;
      raw_total_rad_ = static_cast<float>(raw) * kCountsToRad;
      zero_offset_rad_ = raw_total_rad_;
      wheel_angle_rad_ = 0.0f;
      vel_filter_.reset(0.0f, 0.0f);
      prev_ms_ = millis();
      has_prev_ = true;
    }
  }
}

bool SlBoard::setAs5600FastMode() {
  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  i2c_.write(sl_cfg::kAs5600ConfReg);
  if (i2c_.endTransmission(false) != 0) return false;
  if (i2c_.requestFrom(static_cast<int>(sl_cfg::kAs5600Address), 1) != 1) return false;

  const uint8_t conf = static_cast<uint8_t>(i2c_.read());
  const uint8_t updated = static_cast<uint8_t>((conf & ~sl_cfg::kAs5600ConfFastMask) |
                                               sl_cfg::kAs5600ConfFastMask);
  if (updated == conf) return true;

  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  i2c_.write(sl_cfg::kAs5600ConfReg);
  i2c_.write(updated);
  return i2c_.endTransmission(true) == 0;
}

bool SlBoard::as5600Alive() {
  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  return i2c_.endTransmission(true) == 0;
}

As5600Status SlBoard::readMagnetStatus() {
  As5600Status st;
  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  i2c_.write(sl_cfg::kAs5600StatusReg);
  if (i2c_.endTransmission(false) != 0) return st;
  if (i2c_.requestFrom(static_cast<int>(sl_cfg::kAs5600Address), 1) != 1) return st;
  st.i2c_ok = true;
  st.raw = static_cast<uint8_t>(i2c_.read());
  st.detected = (st.raw & sl_cfg::kAs5600StatusMdMask) != 0;
  st.too_weak = (st.raw & sl_cfg::kAs5600StatusMlMask) != 0;
  st.too_strong = (st.raw & sl_cfg::kAs5600StatusMhMask) != 0;
  return st;
}

bool SlBoard::readRawAngle(uint16_t& out_raw) {
  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  i2c_.write(sl_cfg::kAs5600RawAngleHiReg);
  if (i2c_.endTransmission(false) != 0) return false;
  if (i2c_.requestFrom(static_cast<int>(sl_cfg::kAs5600Address), 2) != 2) return false;
  const uint8_t hi = static_cast<uint8_t>(i2c_.read()) & 0x0Fu;
  const uint8_t lo = static_cast<uint8_t>(i2c_.read());
  out_raw = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
  return true;
}

bool SlBoard::updateWheelEncoder(uint32_t now_ms) {
  uint16_t raw = 0;
  if (!readRawAngle(raw)) {
    if (++fail_streak_ >= 3) {
      as5600_ok_ = false;
      wheel_vel_rad_s_ = 0.0f;
    }
    return false;
  }
  const bool was_ok = as5600_ok_;
  fail_streak_ = 0;
  as5600_ok_ = true;

  if (!has_prev_) {
    last_raw_ = raw;
    full_turns_ = 0;
    raw_total_rad_ = static_cast<float>(raw) * kCountsToRad;
    zero_offset_rad_ = raw_total_rad_;
    wheel_angle_rad_ = 0.0f;
    vel_filter_.reset(0.0f, 0.0f);
    wheel_vel_rad_s_ = 0.0f;
    prev_ms_ = now_ms;
    has_prev_ = true;
    return true;
  }

  const int diff = static_cast<int>(raw) - static_cast<int>(last_raw_);
  if (diff > kWrapHalfCounts) {
    --full_turns_;
  } else if (diff < -kWrapHalfCounts) {
    ++full_turns_;
  }
  last_raw_ = raw;
  raw_total_rad_ = (static_cast<float>(full_turns_) * 4096.0f + static_cast<float>(raw)) *
                   kCountsToRad;
  const float signed_rad = raw_total_rad_ - zero_offset_rad_;
  wheel_angle_rad_ = invert_wheel_ ? -signed_rad : signed_rad;

  if (!was_ok) {
    // Re-sync velocity baseline after an I2C outage so recovery does not inject a velocity spike.
    vel_filter_.reset(wheel_angle_rad_, 0.0f);
    prev_ms_ = now_ms;
    wheel_vel_rad_s_ = 0.0f;
    return true;
  }

  const uint32_t dt_ms = static_cast<uint32_t>(now_ms - prev_ms_);
  if (dt_ms > 0) {
    const float dt_s = static_cast<float>(dt_ms) * 1e-3f;
    vel_filter_.update(wheel_angle_rad_, dt_s);
    wheel_vel_rad_s_ = vel_filter_.velocityRadS();
    prev_ms_ = now_ms;
  }
  return true;
}

void SlBoard::resetOdometry() {
  zero_offset_rad_ = raw_total_rad_;
  wheel_angle_rad_ = 0.0f;
  vel_filter_.reset(0.0f, 0.0f);
  wheel_vel_rad_s_ = 0.0f;
  prev_ms_ = millis();
}

void SlBoard::setInvertWheelEncoder(bool inv) {
  if (invert_wheel_ == inv) return;
  invert_wheel_ = inv;
  wheel_angle_rad_ = -wheel_angle_rad_;
  wheel_vel_rad_s_ = -wheel_vel_rad_s_;
  vel_filter_.reset(wheel_angle_rad_, wheel_vel_rad_s_);
}

float SlBoard::vinVolts() const {
  return analogReadMilliVolts(sl_cfg::kVinSensePin) * sl_cfg::kVinDividerRatio / 1000.0f;
}

bool SlBoard::undervoltageStart() const { return vinVolts() < sl_cfg::kUndervoltageStartVolts; }

bool SlBoard::undervoltageRun() const { return vinVolts() < sl_cfg::kUndervoltageRunVolts; }
