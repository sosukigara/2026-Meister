#include "sl_board.h"

#include <cmath>

#include "sl_config.h"

namespace {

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
      tracker_(sl_ctrl::As5600TrackerConfig{
          sl_cfg::kAs5600Alpha, sl_cfg::kAs5600Beta, sl_cfg::kAs5600MaxTrackCountsPerSec,
          sl_cfg::kAs5600TrackSlackCounts, sl_cfg::kAs5600ResidualGateRad}) {
  tracker_.setInvert(invert_wheel_.load(std::memory_order_relaxed));
}

void SlBoard::begin() {
  if (!i2c_mutex_) {
    i2c_mutex_ = xSemaphoreCreateMutex();
    if (!i2c_mutex_) {
      Serial.println(F("#ERR SlBoard failed to create I2C mutex"));
    }
  }
  i2c_.begin(sda_pin_, scl_pin_, sl_cfg::kI2cClockHz);
  i2c_.setTimeOut(sl_cfg::kI2cTimeoutMs);  // Keep I2C NACK/bus-glitch stalls short
  if (poll_vin_) updateVin();

  const bool fast_ok = setAs5600FastMode();
  as5600_ok_.store(fast_ok, std::memory_order_relaxed);
  if (fast_ok) {
    ScopedMutex lock(i2c_mutex_);
    uint16_t raw = 0;
    if (lock.locked() && readRawAngleConsistentLocked(raw) == RawReadStatus::kOk) {
      last_raw_.store(raw, std::memory_order_relaxed);
      tracker_.seed(raw, millis());
      wheel_angle_rad_.store(0.0f, std::memory_order_relaxed);
      wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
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
  return setAs5600FastModeLocked();
}

bool SlBoard::setAs5600FastModeLocked() {
  auto read_conf = [&](uint8_t& out) -> bool {
    i2c_.beginTransmission(sl_cfg::kAs5600Address);
    i2c_.write(sl_cfg::kAs5600ConfReg);
    if (i2c_.endTransmission(false) != 0) return false;
    if (i2c_.requestFrom(static_cast<int>(sl_cfg::kAs5600Address), 1) != 1) return false;
    out = static_cast<uint8_t>(i2c_.read());
    return true;
  };
  // A noisy single byte must not be written back and latch unrelated CONF bits.
  uint8_t conf = 0;
  uint8_t conf_check = 0;
  if (!read_conf(conf) || !read_conf(conf_check) || conf != conf_check) return false;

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

SlBoard::RawReadStatus SlBoard::readRawAngleOnceLocked(uint16_t& out_raw) {
  i2c_.beginTransmission(sl_cfg::kAs5600Address);
  i2c_.write(sl_cfg::kAs5600RawAngleHiReg);
  if (i2c_.endTransmission(false) != 0) return RawReadStatus::kBusFailure;
  if (i2c_.requestFrom(static_cast<int>(sl_cfg::kAs5600Address), 2) != 2) {
    return RawReadStatus::kBusFailure;
  }
  const uint8_t hi = static_cast<uint8_t>(i2c_.read());
  const uint8_t lo = static_cast<uint8_t>(i2c_.read());
  if (!sl_ctrl::as5600BytesValid(hi, lo)) return RawReadStatus::kCorrupt;
  out_raw = static_cast<uint16_t>((static_cast<uint16_t>(hi & 0x0Fu) << 8) | lo);
  return RawReadStatus::kOk;
}

SlBoard::RawReadStatus SlBoard::readRawAngleConsistentLocked(uint16_t& out_raw) {
  uint16_t samples[sl_cfg::kAs5600ReadAttempts];
  int sample_count = 0;
  for (int attempt = 0; attempt < sl_cfg::kAs5600ReadAttempts; ++attempt) {
    uint16_t raw = 0;
    const RawReadStatus status = readRawAngleOnceLocked(raw);
    if (status == RawReadStatus::kBusFailure) return RawReadStatus::kBusFailure;
    if (status == RawReadStatus::kCorrupt) {
      corrupt_reads_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }
    samples[sample_count++] = raw;
    const int idx = sl_ctrl::findConsistentAngleSample(
        samples, sample_count, sl_cfg::kAs5600ReadMatchToleranceCounts);
    if (idx >= 0) {
      out_raw = samples[idx];
      if (as5600_fast_mode_dirty_) {
        if (setAs5600FastModeLocked()) as5600_fast_mode_dirty_ = false;
      }
      return RawReadStatus::kOk;
    }
  }
  if (sample_count >= 2) {
    mismatch_ticks_.fetch_add(1, std::memory_order_relaxed);
    return RawReadStatus::kInconsistent;
  }
  return RawReadStatus::kCorrupt;
}

void SlBoard::recoverI2cBusLocked() {
  i2c_.end();
  pinMode(sda_pin_, OUTPUT_OPEN_DRAIN);
  pinMode(scl_pin_, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda_pin_, HIGH);
  digitalWrite(scl_pin_, HIGH);
  delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);
  for (int i = 0; i < sl_cfg::kI2cRecoverSclPulses; ++i) {
    digitalWrite(scl_pin_, LOW);
    delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);
    digitalWrite(scl_pin_, HIGH);
    delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);
  }
  // STOP condition: SDA must rise while SCL is high.
  digitalWrite(scl_pin_, LOW);
  delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);
  digitalWrite(sda_pin_, LOW);
  delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);
  digitalWrite(scl_pin_, HIGH);
  delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);
  digitalWrite(sda_pin_, HIGH);
  delayMicroseconds(sl_cfg::kI2cRecoverHalfPeriodUs);

  i2c_.begin(sda_pin_, scl_pin_, sl_cfg::kI2cClockHz);
  i2c_.setTimeOut(sl_cfg::kI2cTimeoutMs);
  i2c_fail_streak_ = 0;
  recoveries_.fetch_add(1, std::memory_order_relaxed);
  // Restore on the next good read so the recovery tick does not add another timeout to the lock hold.
  as5600_fast_mode_dirty_ = true;
}

bool SlBoard::noteEncoderFailure() {
  if (fail_streak_ < sl_cfg::kAs5600FailStreak) ++fail_streak_;
  if (fail_streak_ >= sl_cfg::kAs5600FailStreak) {
    as5600_ok_.store(false, std::memory_order_relaxed);
    tracker_.clearVelocity();
    wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
  }
  return false;
}

bool SlBoard::updateWheelEncoder(uint32_t now_ms) {
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return false;
  uint16_t raw = 0;
  const RawReadStatus read_status = readRawAngleConsistentLocked(raw);
  if (read_status != RawReadStatus::kOk) {
    if (read_status == RawReadStatus::kBusFailure) {
      i2c_failures_.fetch_add(1, std::memory_order_relaxed);
      if (++i2c_fail_streak_ >= sl_cfg::kAs5600BusRecoveryFailStreak) {
        recoverI2cBusLocked();
      }
    } else {
      i2c_fail_streak_ = 0;
    }
    return noteEncoderFailure();
  }
  i2c_fail_streak_ = 0;
  const bool was_ok = as5600_ok_.load(std::memory_order_relaxed);
  const sl_ctrl::As5600Sample sample =
      (!was_ok || !tracker_.initialized()) ? tracker_.reseed(raw, now_ms)
                                           : tracker_.update(raw, now_ms);
  if (!sample.accepted) {
    if (sample.rejected_delta) jump_rejects_.fetch_add(1, std::memory_order_relaxed);
    if (sample.rejected_residual) residual_rejects_.fetch_add(1, std::memory_order_relaxed);
    return noteEncoderFailure();
  }
  fail_streak_ = 0;
  as5600_ok_.store(true, std::memory_order_relaxed);
  last_raw_.store(raw, std::memory_order_relaxed);
  wheel_angle_rad_.store(sample.angle_rad, std::memory_order_relaxed);
  wheel_vel_rad_s_.store(sample.velocity_rad_s, std::memory_order_relaxed);
  return true;
}

void SlBoard::resetOdometry() {
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return;
  tracker_.resetOdometry(millis());
  wheel_angle_rad_.store(0.0f, std::memory_order_relaxed);
  wheel_vel_rad_s_.store(0.0f, std::memory_order_relaxed);
}

void SlBoard::setInvertWheelEncoder(bool inv) {
  ScopedMutex lock(i2c_mutex_);
  if (!lock.locked()) return;
  if (invert_wheel_.load(std::memory_order_relaxed) == inv) return;
  tracker_.setInvert(inv);
  invert_wheel_.store(inv, std::memory_order_relaxed);
  wheel_angle_rad_.store(tracker_.angleRad(), std::memory_order_relaxed);
  wheel_vel_rad_s_.store(tracker_.velocityRadS(), std::memory_order_relaxed);
}

sl_ctrl::As5600Stats SlBoard::as5600Stats() const {
  sl_ctrl::As5600Stats s;
  s.i2c_failures = i2c_failures_.load(std::memory_order_relaxed);
  s.corrupt_reads = corrupt_reads_.load(std::memory_order_relaxed);
  s.mismatch_ticks = mismatch_ticks_.load(std::memory_order_relaxed);
  s.jump_rejects = jump_rejects_.load(std::memory_order_relaxed);
  s.residual_rejects = residual_rejects_.load(std::memory_order_relaxed);
  s.recoveries = recoveries_.load(std::memory_order_relaxed);
  return s;
}

float SlBoard::readVinDirect() const {
  return analogReadMilliVolts(sl_cfg::kVinSensePin) * sl_cfg::kVinDividerRatio / 1000.0f;
}

void SlBoard::updateVin() {
  if (!poll_vin_) return;
  shared_vin_volts_.store(readVinDirect(), std::memory_order_relaxed);
}
