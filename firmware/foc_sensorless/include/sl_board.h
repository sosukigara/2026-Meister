#ifndef SL_BOARD_H
#define SL_BOARD_H

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <atomic>
#include <cstdint>

#include "sl_encoder_guard.h"

struct As5600Status {
  bool i2c_ok = false;
  bool detected = false;    // MD (bit 5)
  bool too_weak = false;    // ML (bit 4)
  bool too_strong = false;  // MH (bit 3)
  uint8_t raw = 0;
};

// Standalone wheel-axis AS5600 reader + board VIN monitor.
// Runs I2C & VIN polling on Core 0 via FreeRTOS task so Core 1 loopFOC() never stalls on I2C.
// Intentionally does NOT inherit from SimpleFOC Sensor so it can never be passed to motor.linkSensor().
class SlBoard {
 public:
  SlBoard(int i2c_bus, int sda_pin, int scl_pin, bool poll_vin = true);

  void begin();
  void startBackgroundTask(uint32_t period_ms = 10);
  bool backgroundTaskRunning() const { return bg_task_ != nullptr; }

  bool setAs5600FastMode();
  bool as5600Alive();
  As5600Status readMagnetStatus();

  // Synchronous update (used by Core 0 task or manual 'E' refresh; never called inside loopFOC).
  bool updateWheelEncoder(uint32_t now_ms);
  void updateVin();
  void resetOdometry();
  void setInvertWheelEncoder(bool inv);
  bool invertWheelEncoder() const { return invert_wheel_.load(std::memory_order_relaxed); }

  // Lock-free getters safe to call from Core 1 FOC loop without blocking.
  bool as5600Ok() const { return as5600_ok_.load(std::memory_order_relaxed); }
  uint16_t rawCounts() const { return last_raw_.load(std::memory_order_relaxed); }
  float wheelAngleRad() const { return wheel_angle_rad_.load(std::memory_order_relaxed); }
  float wheelVelocityRadS() const { return wheel_vel_rad_s_.load(std::memory_order_relaxed); }

  float vinVolts() const { return shared_vin_volts_.load(std::memory_order_relaxed); }
  sl_ctrl::As5600Stats as5600Stats() const;

 private:
  enum class RawReadStatus { kOk, kBusFailure, kCorrupt, kInconsistent };

  static void bgTaskEntry(void* arg);
  RawReadStatus readRawAngleOnceLocked(uint16_t& out_raw);
  RawReadStatus readRawAngleConsistentLocked(uint16_t& out_raw);
  bool setAs5600FastModeLocked();
  void recoverI2cBusLocked();
  bool noteEncoderFailure();
  float readVinDirect() const;

  TwoWire i2c_;
  int sda_pin_;
  int scl_pin_;
  bool poll_vin_ = true;
  SemaphoreHandle_t i2c_mutex_ = nullptr;
  TaskHandle_t bg_task_ = nullptr;
  uint32_t bg_period_ms_ = 10;

  std::atomic<bool> as5600_ok_{false};
  std::atomic<bool> invert_wheel_{false};
  std::atomic<uint16_t> last_raw_{0};
  std::atomic<float> wheel_angle_rad_{0.0f};
  std::atomic<float> wheel_vel_rad_s_{0.0f};
  static std::atomic<float> shared_vin_volts_;

  sl_ctrl::As5600Tracker tracker_;
  std::atomic<uint32_t> i2c_failures_{0};
  std::atomic<uint32_t> corrupt_reads_{0};
  std::atomic<uint32_t> mismatch_ticks_{0};
  std::atomic<uint32_t> jump_rejects_{0};
  std::atomic<uint32_t> residual_rejects_{0};
  std::atomic<uint32_t> recoveries_{0};
  uint8_t fail_streak_ = 0;
  uint8_t i2c_fail_streak_ = 0;
  bool as5600_fast_mode_dirty_ = false;
};

#endif  // SL_BOARD_H
