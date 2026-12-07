#ifndef FOC_DRIVE_H
#define FOC_DRIVE_H

#include <Arduino.h>
#include <SimpleFOC.h>

#include "foc_board.h"
#include "foc_config.h"

class FocDrive {
 public:
  FocDrive(FocBoard& board, const foc_cfg::MotorPins& pins, const char* name, bool invert,
           Print& monitor);

  // Two-phase bring-up: call beginDrivers() on both channels before either beginMotor()
  // because motor_.init() raises the shared ENABLE pin.
  bool beginDrivers();
  bool beginMotor();

  const char* name() const { return name_; }
  bool ready() const { return ready_; }
  bool faulted() const { return fault_; }
  bool polePairsConfirmed() const { return pole_pairs_confirmed_; }

  bool calibrate();
  bool setAlignVoltage(float volts);
  bool setCurrentLimit(float amps);
  bool setPolePairs(int pairs);
  bool setOpenLoopVoltage(float volts);

  bool commandTorque(float torque);
  bool commandVelocity(float vel_rps);
  bool commandAngle(float rad);
  bool commandOpenLoopVelocity(float vel_rps);

  bool diagnose();
  bool probeCurrents();

  void stop();          // does not clear a latched fault; use clearFault() / 'S'
  void emergencyStop(); // stops and latches fault until 'S'
  void clearFault();

  void poll();

  bool enabled() const { return motor_.enabled != 0; }
  bool openLoopActive() const {
    return motor_.controller == MotionControlType::velocity_openloop ||
           motor_.controller == MotionControlType::angle_openloop;
  }
  uint8_t modeCode() const { return static_cast<uint8_t>(motor_.controller); }
  float angleForTelemetry() {
    if (!sensor_ok_) return applyInvert(motor_.shaft_angle);
    const float raw = sensor_.getAngle();
    const float dir = (motor_.sensor_direction == Direction::CCW) ? -1.0f : 1.0f;
    return applyInvert(raw * dir);
  }
  float shaftVelocityRps() const { return applyInvert(motor_.shaft_velocity / _2PI); }
  float phaseCurrentMax() const { return phase_current_max_; }
  float currentQ() const { return applyInvert(motor_.current.q); }
  float currentD() const { return motor_.current.d; }
  float voltageQ() const { return applyInvert(motor_.voltage.q); }
  float voltageD() const { return motor_.voltage.d; }

  // SimpleFOC 2.2.1 has no reset API and protected integrator state; reconstructs PID.
  void resetVelocityPid();

 private:
  bool motionAllowed();
  bool prepareClosedLoop(MotionControlType type);
  bool startOpenLoop(float target_rad_s);
  bool checkMagnetBeforeAlign();
  bool checkHealth(uint32_t now);
  bool checkOvervoltage(uint32_t now);
  bool checkOverCurrent(uint32_t now, float trip_amps, uint32_t trip_ms);
  bool checkCurrentSenseFeedback(uint32_t now);
  bool checkDesync(uint32_t now);
  void updateDynamicVoltageLimit();

  void applyGains();
  void printPrefix();
  void reportZeroElec(const char* tag);
  bool alignNow(float volts, const char* ok_tag);
  float applyInvert(float v) const { return invert_ ? -v : v; }
  float readPhaseCurrentMax();  // max(|ia|, |ib|, |ia+ib|); ic is not wired

  FocBoard& board_;
  foc_cfg::MotorPins pins_;
  const char* name_;
  bool invert_;
  Print& monitor_;
  BLDCDriver3PWM driver_;
  InlineCurrentSense cs_;
  MagneticSensorI2C sensor_;
  BLDCMotor motor_;

  bool ready_ = false;
  bool sensor_ok_ = false;
  bool motor_inited_ = false;
  bool fault_ = false;
  bool pole_pairs_confirmed_ = false;
  float target_ = 0.0f;
  uint32_t openloop_t0ms_ = 0;
  bool openloop_cool_active_ = false;
  uint32_t openloop_cool_since_ms_ = 0;
  uint32_t openloop_cool_duration_ms_ = 0;
  uint32_t last_motion_cmd_ms_ = 0;
  float user_current_limit_ = foc::kCurrentLimitDefault;
  float openloop_voltage_ = foc_cfg::kOpenLoopVoltageVolts;

  foc::LeakyDebounce current_over_db_;
  foc::LeakyDebounce current_hard_db_;
  float phase_current_max_ = 0.0f;

  uint32_t last_ovp_ms_ = 0;
  uint32_t last_health_ms_ = 0;
  uint32_t last_idle_sensor_ms_ = 0;
  bool vin_low_ = false;
  uint32_t vin_low_since_ms_ = 0;
  bool vin_high_ = false;
  uint32_t vin_high_since_ms_ = 0;
  uint8_t sensor_fail_count_ = 0;

  bool cs_suspect_ = false;
  uint32_t cs_suspect_since_ms_ = 0;

  bool desync_suspect_ = false;
  uint32_t desync_since_ms_ = 0;
};

#endif  // FOC_DRIVE_H
