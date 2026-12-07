#ifndef SL_BOARD_H
#define SL_BOARD_H

#include <Arduino.h>
#include <Wire.h>

#include <cstdint>

#include "sl_control_math.h"

struct As5600Status {
  bool i2c_ok = false;
  bool detected = false;    // MD (bit 5)
  bool too_weak = false;    // ML (bit 4)
  bool too_strong = false;  // MH (bit 3)
  uint8_t raw = 0;
};

// Standalone wheel-axis AS5600 reader + board VIN monitor.
// Intentionally does NOT inherit from SimpleFOC Sensor so it can never be passed to motor.linkSensor().
class SlBoard {
 public:
  SlBoard(int i2c_bus, int sda_pin, int scl_pin);

  void begin();

  bool setAs5600FastMode();
  bool as5600Alive();
  As5600Status readMagnetStatus();

  // Call at 50-100 Hz (never inside loopFOC) to update wheel odometry & filtered velocity.
  bool updateWheelEncoder(uint32_t now_ms);
  void resetOdometry();
  void setInvertWheelEncoder(bool inv);
  bool invertWheelEncoder() const { return invert_wheel_; }

  bool as5600Ok() const { return as5600_ok_; }
  uint16_t rawCounts() const { return last_raw_; }
  float wheelAngleRad() const { return wheel_angle_rad_; }
  float wheelVelocityRadS() const { return wheel_vel_rad_s_; }

  float vinVolts() const;
  bool undervoltageStart() const;
  bool undervoltageRun() const;

 private:
  bool readRawAngle(uint16_t& out_raw);

  TwoWire i2c_;
  int sda_pin_;
  int scl_pin_;
  bool as5600_ok_ = false;
  bool has_prev_ = false;
  bool invert_wheel_ = false;
  uint16_t last_raw_ = 0;
  int32_t full_turns_ = 0;
  float raw_total_rad_ = 0.0f;
  float zero_offset_rad_ = 0.0f;
  float wheel_angle_rad_ = 0.0f;
  sl_ctrl::AlphaBetaFilter vel_filter_;
  float wheel_vel_rad_s_ = 0.0f;
  uint32_t prev_ms_ = 0;
  uint8_t fail_streak_ = 0;
};

#endif  // SL_BOARD_H
