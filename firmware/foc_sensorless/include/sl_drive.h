#ifndef SL_DRIVE_H
#define SL_DRIVE_H

#include <Arduino.h>
#include <SimpleFOC.h>

#if USE_SENSORLESS_OBSERVER
#include <SimpleFOCDrivers.h>
#include "encoders/MXLEMMING_observer/MXLEMMINGObserverSensor.h"

// Thin subclass so stop/resync can zero Sensor's protected full_rotations & velocity without delay(1).
class ResettableMXLEMMINGObserver : public MXLEMMINGObserverSensor {
 public:
  explicit ResettableMXLEMMINGObserver(const FOCMotor& m) : MXLEMMINGObserverSensor(m) {}

  void resetState() {
    flux_alpha = 0.0f;
    flux_beta = 0.0f;
    i_alpha_prev = 0.0f;
    i_beta_prev = 0.0f;
    electrical_angle = 0.0f;
    electrical_angle_prev = 0.0f;
    angle_track = 0.0f;
    sensor_cnt = 0;
    velocity = 0.0f;
    angle_prev = 0.0f;
    vel_angle_prev = 0.0f;
    full_rotations = 0;
    vel_full_rotations = 0;
    const long now_us = _micros();
    angle_prev_ts = now_us;
    vel_angle_prev_ts = now_us;
  }
};
#endif

#include "sl_board.h"
#include "sl_config.h"
#include "sl_state_machine.h"

class SlDrive {
 public:
  SlDrive(SlBoard& board, const sl_cfg::ChannelPins& pins = sl_cfg::kActivePins,
          int channel_id = FOC_ACTIVE_CHANNEL);

  void begin(bool park_inactive_pins = true);
  void poll();

  // Verification steps:
  bool runStep1CurrentSenseCheck();
  bool runStep2CharacteriseMotor(float voltage_v);
  bool runStep3NoLoadMotorRps(float motor_rps);
  bool runStep4WheelRps(float wheel_rps);

  // ROS 2 umeonigiri_foc_bridge protocol helpers (W / C commands):
  bool runBridgeMotorRps(float motor_rps);
  bool calibrateCurrentSense();
  void printBridgeTelemetryIfDue(uint32_t now_ms);

  void stop();
  void emergencyStop(const char* reason);
  void clearFault();

  // Runtime tuning commands
  bool setPolePairs(int pp);
  bool setResistance(float ohms);
  bool setInductanceMilliHenry(float mh);
  bool setKvRating(float kv);
  bool setCurrentLimit(float amps);
  bool setVoltageLimit(float volts);
  bool setOpenLoopCurrent(float amps);
  bool setMaxBusCurrent(float amps);
  bool autoTuneCurrentController(float bw_hz_override = 0.0f);

  void printStatus();
  void printEncoderStatus();
  void setTelemetryEnabled(bool en);
  void resetOdometry();
  void printTelemetryIfDue(uint32_t now_ms);

  bool enabled() const { return motor_.enabled != 0; }
  bool faulted() const { return sm_.state() == sl_ctrl::DriveState::FAULT; }

 private:
  bool ensureCurrentSenseAligned();
  void applyGains();
  void applyClosedLoopLimits();
  void recomputeObserverFluxLinkage();
  void resetObserver();
  void clearRuntimeOutputs();
  float estimateBemfVolts(float motor_rad_s) const;
  float measuredLoopFocHz() const;
  float readPhaseCurrentMax(PhaseCurrent_s& out_raw);
  bool checkOverCurrent(uint32_t now_ms, float peak_a);
  bool checkVinRun(uint32_t now_ms);

  SlBoard& board_;
  sl_cfg::ChannelPins pins_;
  int channel_id_ = 0;
  BLDCDriver3PWM driver_;
  InlineCurrentSense cs_;
  BLDCMotor motor_;
#if USE_SENSORLESS_OBSERVER
  ResettableMXLEMMINGObserver observer_;
#endif
  sl_ctrl::DriveStateMachine sm_;

  bool cs_aligned_ = false;
  bool outer_loop_enabled_ = false;
  bool telemetry_enabled_ = true;
  float cmd_motor_rad_s_ = 0.0f;
  float user_current_limit_ = sl_cfg::kCurrentLimitDefaultA;
  float user_voltage_limit_ = sl_cfg::kVoltageLimitDefaultV;
  float openloop_current_ = sl_cfg::kOpenLoopCurrentDefaultA;
  float max_bus_current_a_ = sl_cfg::kMaxBusCurrentDefaultA;
  float active_current_limit_ = sl_cfg::kOpenLoopCurrentDefaultA;
  float handoff_iq_ff_ = 0.0f;
  float last_bus_current_est_ = 0.0f;
  float last_phase_err_rad_ = 0.0f;
  bool phase_valid_ = false;

  sl_ctrl::StateOutput last_out_;
  PhaseCurrent_s last_phase_c_{0.0f, 0.0f, 0.0f};
  float last_peak_a_ = 0.0f;
  float last_obs_vel_ = 0.0f;

  uint32_t last_outer_ms_ = 0;
  uint32_t last_oc_ms_ = 0;
  uint32_t last_telem_ms_ = 0;

  bool oc_active_ = false;
  uint32_t oc_since_ms_ = 0;
  bool hard_oc_active_ = false;
  uint32_t hard_oc_since_ms_ = 0;
  bool vin_low_ = false;
  uint32_t vin_low_since_ms_ = 0;
};

#endif  // SL_DRIVE_H
