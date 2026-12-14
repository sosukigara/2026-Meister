#include "sl_board.h"

#include <cmath>

#include "sl_config.h"

namespace {

constexpr float kCountsToRad = 6.28318530718f / 4096.0f;
constexpr int kWrapHalfCounts = 2048;

class ScopedMutex {
 public:
  explicit ScopedMutex(SemaphoreHandle_t m) : m_(m) {
    if (m_) locked_ = (xSemaphoreTake(m_, pdMS_TO_TICKS(15)) == pdTRUE);
  }
  ~ScopedMutex() {
    if (m_ && locked_) xSemaphoreGive(m_);
  }
  bool locked() const { return m_ != nullptr && locked_; }

 private:
  SemaphoreHandle_t m_;
  bool locked_ = false;
};

}  // namespace

std::atomic<float> SlBoard::shared_vin_volts_{12.0f};

SlBoard::SlBoard(int i2c_bus, int sda_pin, int scl_pin, bool poll_vin)
    : i2c_(i2c_bus),
      sda_pin_(sda_pin),
      scl_pin_(scl_pin),
      poll_vin_(poll_vin),
      invert_wheel_(sl_cfg::kInvertWheelEncoderDefault),
      vel_filter_(sl_cfg::kAs5600Alpha, sl_cfg::kAs5600Beta) {}

void SlBoard::begin() {
  if (!i2c_mutex_) {
    i2c_mutex_ = xSemaphoreCreateMutex();
    if (!i2c_mutex_) {
      Serial.println(F("#ERR SlBoard failed to create I2C mutex"));
    }
  }
  i2c_.begin(sda_pin_, scl_pin_, sl_cfg::kI2cClockHz);
  i2c_.setTimeOut(5);  // Keep I2C NACK/bus-glitch stalls short
  if (poll_vin_) updateVin();

  const bool fast_ok = setAs5600FastMode();
  as5600_ok_.store(fast_ok, std::memory_order_relaxed);
  if (fast_ok) {
    ScopedMutex lock(i2c_mutex_);
    uint16_t raw = 0;
    if (lock.locked() && readRawAngleLocked(raw)) {
      prev_raw_ = raw;
      last_raw_.store(raw, std::memory_order_relaxed);
      raw_total_counts_ = static_cast<int64_t>(raw);
      zero_offset_counts_ = raw_total_counts_;
      wheel_angle_rad_.store(0.0f, std::memory_order_relaxed);
      wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
      vel_filter_.reset(0.0f, 0.0f);
      prev_ms_ = millis();
      has_prev_ = true;
    }
  }
}

void SlBoard::bgTaskEntry(void* arg) {
  auto* self = static_cast<SlBoard*>(arg);
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period_ticks = pdMS_TO_TICKS(self->bg_period_ms_ > 0 ? self->bg_period_ms_ : 10);
  for (;;) {
    self->updateWheelEncoder(millis());
    if (self->poll_vin_) self->updateVin();
    vTaskDelayUntil(&last_wake, period_ticks > 0 ? period_ticks : 1);
  }
}

void SlBoard::startBackgroundTask(uint32_t period_ms) {
  if (bg_task_ != nullptr) return;
  bg_period_ms_ = period_ms > 0 ? period_ms : sl_cfg::kOuterLoopPeriodMs;
  if (xTaskCreatePinnedToCore(&SlBoard::bgTaskEntry, "sl_io", sl_cfg::kIoTaskStackBytes, this,
                              sl_cfg::kIoTaskPriority, &bg_task_, sl_cfg::kIoTaskCore) != pdPASS) {
    bg_task_ = nullptr;
    Serial.println(F("#ERR SlBoard failed to start background task"));
  }
}

bool SlBoard::setAs5600FastMode() {
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return false;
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
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return false;
  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  return i2c_.endTransmission(true) == 0;
}

As5600Status SlBoard::readMagnetStatus() {
  As5600Status st;
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return st;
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

bool SlBoard::readRawAngleLocked(uint16_t& out_raw) {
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
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return false;
  uint16_t raw = 0;
  if (!readRawAngleLocked(raw)) {
    if (++fail_streak_ >= 3) {
      as5600_ok_.store(false, std::memory_order_relaxed);
      wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
    }
    return false;
  }
  const bool was_ok = as5600_ok_.load(std::memory_order_relaxed);
  fail_streak_ = 0;
  as5600_ok_.store(true, std::memory_order_relaxed);

  if (!has_prev_) {
    prev_raw_ = raw;
    last_raw_.store(raw, std::memory_order_relaxed);
    full_turns_ = 0;
    raw_total_counts_ = static_cast<int64_t>(raw);
    zero_offset_counts_ = raw_total_counts_;
    wheel_angle_rad_.store(0.0f, std::memory_order_relaxed);
    vel_filter_.reset(0.0f, 0.0f);
    wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
    prev_ms_ = now_ms;
    has_prev_ = true;
    return true;
  }

  const int diff = static_cast<int>(raw) - static_cast<int>(prev_raw_);
  if (diff > kWrapHalfCounts) {
    --full_turns_;
  } else if (diff < -kWrapHalfCounts) {
    ++full_turns_;
  }
  prev_raw_ = raw;
  last_raw_.store(raw, std::memory_order_relaxed);
  raw_total_counts_ =
      static_cast<int64_t>(full_turns_) * 4096LL + static_cast<int64_t>(raw);
  const float signed_rad = static_cast<float>(
      static_cast<double>(raw_total_counts_ - zero_offset_counts_) *
      static_cast<double>(kCountsToRad));
  const float angle = invert_wheel_.load(std::memory_order_relaxed) ? -signed_rad : signed_rad;
  wheel_angle_rad_.store(angle, std::memory_order_relaxed);

  if (!was_ok) {
    // Re-sync velocity baseline after an I2C outage so recovery does not inject a velocity spike.
    vel_filter_.reset(angle, 0.0f);
    prev_ms_ = now_ms;
    wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
    return true;
  }

  const uint32_t dt_ms = static_cast<uint32_t>(now_ms - prev_ms_);
  if (dt_ms > 0x80000000u) {
    prev_ms_ = now_ms;
  } else if (dt_ms > 0u) {
    const float dt_s = static_cast<float>(dt_ms) * 1e-3f;
    vel_filter_.update(angle, dt_s);
    wheel_vel_rad_s_.store(vel_filter_.velocityRadS(), std::memory_order_relaxed);
    prev_ms_ = now_ms;
  }
  return true;
}

void SlBoard::resetOdometry() {
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return;
  zero_offset_counts_ = raw_total_counts_;
  wheel_angle_rad_.store(0.0f, std::memory_order_relaxed);
  vel_filter_.reset(0.0f, 0.0f);
  wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
  prev_ms_ = millis();
}

void SlBoard::setInvertWheelEncoder(bool inv) {
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return;
  if (invert_wheel_.load(std::memory_order_relaxed) == inv) return;
  invert_wheel_.store(inv, std::memory_order_relaxed);
  const float new_angle = -wheel_angle_rad_.load(std::memory_order_relaxed);
  const float new_vel = -wheel_vel_rad_s_.load(std::memory_order_relaxed);
  wheel_angle_rad_.store(new_angle, std::memory_order_relaxed);
  wheel_vel_rad_s_.store(new_vel, std::memory_order_relaxed);
  vel_filter_.reset(new_angle, new_vel);
}

float SlBoard::readVinDirect() const {
  return analogReadMilliVolts(sl_cfg::kVinSensePin) * sl_cfg::kVinDividerRatio / 1000.0f;
}

void SlBoard::updateVin() {
  if (!poll_vin_) return;
  shared_vin_volts_.store(readVinDirect(), std::memory_order_relaxed);
}

bool SlBoard::undervoltageStart() const {
  const float v = vinVolts();
  return !std::isfinite(v) || v < sl_cfg::kUndervoltageStartVolts;
}

bool SlBoard::undervoltageRun() const {
  const float v = vinVolts();
  return !std::isfinite(v) || v < sl_cfg::kUndervoltageRunVolts;
}

bool SlBoard::overvoltageTrip() const {
  const float v = vinVolts();
  return !std::isfinite(v) || v >= sl_cfg::kVinOvpHardTripV;
}
