#ifndef SL_DRIVE_H
#define SL_DRIVE_H

#include <Arduino.h>
#include <SimpleFOC.h>

#if USE_SENSORLESS_OBSERVER
#include "sl_active_flux_sensor.h"
#endif

#include "sl_board.h"
#include "sl_caching_current_sense.h"
#include "sl_config.h"
#include "sl_control_math.h"
#include "sl_observer.h"
#include "sl_power_profile.h"
#include "sl_safety_math.h"
#include "sl_state_machine.h"
#include "sl_protocol.h"
#include "sl_storage.h"

class SlDrive {
 public:
  SlDrive(SlBoard& board, const sl_cfg::ChannelPins& pins = sl_cfg::kActivePins,
          int channel_id = FOC_ACTIVE_CHANNEL);

  // Two-phase bring-up: call beginDriver() on all channels before alignIfPowered()
  // so shared GPIO12 ENABLE is never raised while the peer channel's PWM pins are uninitialized.
  void beginDriver(bool park_inactive_pins = true);
  void alignIfPowered();
  void begin(bool park_inactive_pins = true);
  void poll(bool peer_active = false);

  // Verification steps:
  bool runStep1CurrentSenseCheck();
  bool runStep2CharacteriseMotor(float voltage_v);
  bool runStep3NoLoadMotorRps(float motor_rps, bool peer_active = false);
  bool runStep4WheelRps(float wheel_rps, bool peer_active = false);

  // ROS 2 umeonigiri_foc_bridge protocol helpers (W / C commands):
  bool runBridgeMotorRps(float motor_rps, bool peer_active = false);
  bool calibrateCurrentSense();
  void printBridgeTelemetryIfDue(uint32_t now_ms);

  void stop();
  void emergencyStop(const char* reason, uint8_t fault_code = sl_proto::kFaultExternal);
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
  bool setDeadTimeVolts(float volts);
  bool setOrtegaGain(float gain_rad_s);
  void setPowerProfile(uint8_t profile_code);
  void setMtpaEnabled(bool enabled);
  const sl_cfg::PowerProfile& powerProfile() const { return power_profile_; }
  float thermalScale() const { return thermal_scale_; }
  uint8_t faultCode() const { return fault_code_; }
  float phaseCurrentPeak() const { return last_peak_a_; }
  float inputVoltage() const { return board_.vinVolts(); }
  uint8_t thermalPercent() const;
  void fillBinaryTelemetry(sl_proto::DualStateFeedback* fb, int channel_index) const;
  void fillDebugTelemetry(sl_proto::DebugStateFeedback* fb, int channel_index) const;
  void clearResyncTelemetryPending() { resync_telem_pending_ = false; }
  bool runPulseIpd(bool verbose = true);
  bool runIdentifyFluxAndDeadTime();
  bool saveCalibrationToNvs();
  bool clearCalibrationNvs();
  bool autoTuneCurrentController(float bw_hz_override = 0.0f);

  void setPeerSpeedScale(float scale);
  bool needsPeerSlowdown() const;

  void printStatus();
  void printEncoderStatus();
  void setTelemetryEnabled(bool en);
  void resetOdometry();
  void printTelemetryIfDue(uint32_t now_ms);

  bool enabled() const { return motor_.enabled != 0; }
  bool faulted() const { return sm_.state() == sl_ctrl::DriveState::FAULT; }
  bool currentSenseAligned() const { return cs_aligned_; }

 private:
  bool ensureCurrentSenseAligned(bool peer_active = false);
  void warnAs5600MagnetIfNeeded();
  void applyGains();
  void applyClosedLoopLimits(float iq_target_a = 0.0f);
  void applyOpenLoopLimits(float motor_rad_s);
  void setSharedEnableForBenchOp(bool high);
  void recomputeObserverFluxLinkage();
  void resetObserver();
  void clearRuntimeOutputs();
  float measuredLoopFocHz() const;
  float currentDeadTimeVolts() const;
  float readPhaseCurrentMax(PhaseCurrent_s& out_raw);
  bool checkOverCurrent(uint32_t now_ms, float peak_a);
  bool vinTooLowToStart() const;
  bool vinOvervoltage() const;
  bool checkVinRun(uint32_t now_ms);

  SlBoard& board_;
  sl_cfg::ChannelPins pins_;
  int channel_id_ = 0;
  BLDCDriver3PWM driver_;
  CachingInlineCurrentSense cs_;
  BLDCMotor motor_;
#if USE_SENSORLESS_OBSERVER
  ActiveFluxOrtegaSensor observer_;
#endif
  sl_ctrl::DriveStateMachine sm_;
  sl_ctrl::ActivePowerDamper if_damper_;
  sl_ctrl::DualFeedbackSpeedController dual_vel_ctrl_;
  uint32_t last_damper_us_ = 0;
  bool has_damper_ts_ = false;
  uint32_t last_dual_vel_us_ = 0;
  bool has_dual_vel_ts_ = false;

  bool cs_aligned_ = false;
  bool outer_loop_enabled_ = false;
  bool as5600_lost_active_ = false;
  uint32_t as5600_lost_since_ms_ = 0;
  bool thermal_fault_active_ = false;
  bool magnet_warned_ = false;
  bool telemetry_enabled_ = true;
  float cmd_motor_rad_s_ = 0.0f;
  float peer_speed_scale_ = 1.0f;
  float v_deadtime_v_ = sl_cfg::kDeadTimeVoltsDefault;
  float user_current_limit_ = sl_cfg::kCurrentLimitDefaultA;
  float user_voltage_limit_ = sl_cfg::kVoltageLimitDefaultV;
  float openloop_current_ = sl_cfg::kOpenLoopCurrentDefaultA;
  float max_bus_current_a_ =
      FOC_DUAL_CHANNEL ? sl_cfg::kMaxBusCurrentSixWheelA : sl_cfg::kMaxBusCurrentDefaultA;
  float active_current_limit_ = sl_cfg::kOpenLoopCurrentDefaultA;
  float last_iq_cmd_ = 0.0f;
  float last_id_cmd_ = 0.0f;
  float last_bus_current_est_ = 0.0f;
  float last_phase_err_rad_ = 0.0f;
  bool phase_valid_ = false;

  sl_ctrl::StateOutput last_out_;
  bool resync_telem_pending_ = false;
  PhaseCurrent_s last_phase_c_{0.0f, 0.0f, 0.0f};
  float last_peak_a_ = 0.0f;
  float last_obs_vel_ = 0.0f;

  uint32_t last_outer_ms_ = 0;
  uint32_t last_telem_ms_ = 0;
  uint32_t ctrl_downsample_cnt_ = sl_cfg::kMotionDownsample;
  uint16_t foc_warmup_ticks_ = 0;
  bool cur_autotuned_from_meas_ = false;

  sl_ctrl::LeakyDebounce oc_db_;
  sl_ctrl::LeakyDebounce hard_oc_db_;
  bool vin_low_ = false;
  uint32_t vin_low_since_ms_ = 0;
  bool vin_high_ = false;
  uint32_t vin_high_since_ms_ = 0;
  bool ipd_ran_for_start_ = false;
  float last_ipd_angle_rad_ = 0.0f;
  bool last_ipd_valid_ = false;
  // 3S LiPo production profile on dual-channel builds (UVLO 9.9 V); bench PSU profile otherwise.
  sl_cfg::PowerProfile power_profile_ =
      FOC_DUAL_CHANNEL ? sl_cfg::kProfileLiPo3SProd : sl_cfg::kProfileBench12V6A;
  sl_ctrl::ThermalI2tGuard thermal_guard_;
  float thermal_scale_ = 1.0f;
  uint8_t fault_code_ = sl_proto::kFaultNone;
  bool mtpa_enabled_ = sl_cfg::kEnableMtpaDefault;
};

#endif  // SL_DRIVE_H
