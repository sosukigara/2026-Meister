#include "sl_drive.h"

#include <algorithm>

#include <cmath>

#include "sl_fault_map.h"

SlDrive::SlDrive(SlBoard& board, const sl_cfg::ChannelPins& pins, int channel_id)
    : board_(board),
      pins_(pins),
      channel_id_(channel_id),
#if FOC_DUAL_CHANNEL
      // Shared GPIO12 ENABLE is managed centrally in main.cpp so stopping one channel never drops the peer.
      driver_(pins_.pwm_a, pins_.pwm_b, pins_.pwm_c),
#else
      driver_(pins_.pwm_a, pins_.pwm_b, pins_.pwm_c, pins_.enable),
#endif
      cs_(sl_cfg::kShuntOhms, sl_cfg::kCurrentSenseGain, pins_.cs_a, pins_.cs_b),
      motor_(sl_cfg::kDefaultPolePairs, sl_cfg::kDefaultPhaseResistanceOhms,
             sl_cfg::kDefaultKvRating, sl_cfg::kDefaultLqH, sl_cfg::kDefaultLdH)
#if USE_SENSORLESS_OBSERVER
      ,
      observer_(motor_)
#endif
      ,
      if_damper_(sl_cfg::kIfDampingGainRadSPerW, sl_cfg::kIfDampingLpfHz,
                 sl_cfg::kIfDampingMaxDeltaRadS),
      dual_vel_ctrl_(sl_cfg::kDualVelKp, sl_cfg::kDualVelKi, sl_cfg::kDualVelKb,
                     sl_cfg::kDualVelIqSlewAPerS) {
  motor_.axis_inductance = {sl_cfg::kDefaultLdH, sl_cfg::kDefaultLqH};
}

void SlDrive::resetObserver() {
#if USE_SENSORLESS_OBSERVER
  observer_.resetState();
#endif
  motor_.LPF_velocity = LowPassFilter(sl_cfg::kLpfVelTf);
  motor_.shaft_velocity = 0.0f;
  motor_.shaft_angle = 0.0f;
  last_obs_vel_ = 0.0f;
  last_phase_err_rad_ = 0.0f;
  phase_valid_ = false;
}

void SlDrive::clearRuntimeOutputs() {
  if_damper_.reset();
  dual_vel_ctrl_.reset(0.0f);
  last_damper_us_ = 0;
  has_damper_ts_ = false;
  last_dual_vel_us_ = 0;
  has_dual_vel_ts_ = false;
  motor_.target = 0.0f;
  motor_.current_sp = 0.0f;
  motor_.current = {0.0f, 0.0f};
  motor_.voltage = {0.0f, 0.0f};
  motor_.feed_forward_voltage = {0.0f, 0.0f};
  motor_.feed_forward_current = {0.0f, 0.0f};
  last_iq_cmd_ = 0.0f;
  last_id_cmd_ = 0.0f;
  motor_.Ualpha = 0.0f;
  motor_.Ubeta = 0.0f;
  last_peak_a_ = 0.0f;
  last_bus_current_est_ = 0.0f;
  oc_db_.reset();
  hard_oc_db_.reset();
  resync_telem_pending_ = false;
  vin_low_ = false;
  vin_high_ = false;
  ipd_ran_for_start_ = false;
  cs_.setCachingEnabled(false);
}

void SlDrive::setPeerSpeedScale(float scale) {
  peer_speed_scale_ = std::isfinite(scale) ? sl_ctrl::clampValue(scale, 0.35f, 1.0f) : 1.0f;
}

bool SlDrive::needsPeerSlowdown() const {
  if (!enabled()) return false;
  return last_out_.state == sl_ctrl::DriveState::OPENLOOP_RAMP || last_out_.resync_triggered ||
         last_out_.soft_fallback_triggered;
}

float SlDrive::currentDeadTimeVolts() const {
#if USE_SENSORLESS_OBSERVER
  return observer_.deadTimeVolts();
#else
  return v_deadtime_v_;
#endif
}

void SlDrive::warnAs5600MagnetIfNeeded() {
  if (magnet_warned_) return;
  const As5600Status st = board_.readMagnetStatus();
  if (st.i2c_ok && (!st.detected || st.too_weak || st.too_strong)) {
    magnet_warned_ = true;
    Serial.print(F("#WARN AS5600 magnet status abnormal (MD="));
    Serial.print(st.detected ? 1 : 0);
    Serial.print(F(" ML="));
    Serial.print(st.too_weak ? 1 : 0);
    Serial.print(F(" MH="));
    Serial.print(st.too_strong ? 1 : 0);
    Serial.println(F(") - check 1-2 mm magnet gap"));
  }
}

void SlDrive::recomputeObserverFluxLinkage() {
#if USE_SENSORLESS_OBSERVER
  observer_.syncParamsFromMotor();
#endif
}

float SlDrive::measuredLoopFocHz() const {
  if (motor_.loopfoc_time_us == 0) return 0.0f;
  return 1e6f / static_cast<float>(motor_.loopfoc_time_us);
}

void SlDrive::applyGains() {
  motor_.PID_current_q.P = sl_cfg::kPidCurrentP;
  motor_.PID_current_q.I = sl_cfg::kPidCurrentI;
  motor_.PID_current_q.output_ramp = sl_cfg::kPidCurrentRampVps;
  motor_.PID_current_q.limit = user_voltage_limit_;
  motor_.PID_current_d.P = sl_cfg::kPidCurrentP;
  motor_.PID_current_d.I = sl_cfg::kPidCurrentI;
  motor_.PID_current_d.output_ramp = sl_cfg::kPidCurrentRampVps;
  motor_.PID_current_d.limit = user_voltage_limit_;
  motor_.LPF_current_q.Tf = sl_cfg::kLpfCurrentTf;
  motor_.LPF_current_d.Tf = sl_cfg::kLpfCurrentTf;
  motor_.PID_velocity.P = sl_cfg::kPidVelP;
  motor_.PID_velocity.I = sl_cfg::kPidVelI;
  motor_.PID_velocity.D = 0.0f;
  motor_.PID_velocity.output_ramp = sl_cfg::kPidVelRamp;
  motor_.PID_velocity.limit = user_current_limit_;
  motor_.LPF_velocity.Tf = sl_cfg::kLpfVelTf;
}

void SlDrive::applyClosedLoopLimits(float iq_target_a) {
  const float ld = (std::isfinite(motor_.axis_inductance.d) && motor_.axis_inductance.d > 0.0f)
                       ? motor_.axis_inductance.d
                       : sl_cfg::kDefaultLdH;
  const float lq = (std::isfinite(motor_.axis_inductance.q) && motor_.axis_inductance.q > 0.0f)
                       ? motor_.axis_inductance.q
                       : sl_cfg::kDefaultLqH;
  const float psi_m =
      sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(motor_.KV_rating, motor_.pole_pairs);

  // SimpleFOC 2.4.0 foc_current already applies internal d-q cross-coupling using axis_inductance;
  // feed forward only BEMF + inverter-output dead-time compensation to avoid double decoupling.
  float vq_ff = sl_ctrl::computeBemfFeedForwardVolts(last_obs_vel_, motor_.KV_rating,
                                                     user_voltage_limit_);
  float vd_ff = 0.0f;
  if (sl_cfg::kEnableOutputDeadTimeComp) {
    const sl_ctrl::DqFeedForward dt_comp = sl_ctrl::computeDeadTimeDqComp(
        motor_.current.d, motor_.current.q, motor_.electrical_angle, currentDeadTimeVolts(),
        sl_cfg::kDeadTimeCurrentThreshA);
    vd_ff += dt_comp.vd_v;
    vq_ff += dt_comp.vq_v;
  }
  const float ff_cap = user_voltage_limit_ * sl_cfg::kFeedForwardVoltageMaxRatio;
  vd_ff = sl_ctrl::clampValue(vd_ff, -ff_cap, ff_cap);
  vq_ff = sl_ctrl::clampValue(vq_ff, -ff_cap, ff_cap);

  motor_.feed_forward_voltage = {vd_ff, vq_ff};
  // Preserve full voltage authority when decelerating/braking against BEMF (iq_target * vq_ff <= 0);
  // only shrink PID_current_q.limit by |vq_ff| when driving in the same direction as BEMF.
  const bool same_dir_q = (iq_target_a * vq_ff) > 0.0f;
  const float pid_q_lim = same_dir_q ? (user_voltage_limit_ - fabsf(vq_ff)) : user_voltage_limit_;
  const float pid_d_lim = user_voltage_limit_ - fabsf(vd_ff);
  motor_.PID_current_q.limit = pid_q_lim > 0.25f ? pid_q_lim : 0.25f;
  motor_.PID_current_d.limit = pid_d_lim > 0.25f ? pid_d_lim : 0.25f;

  // MTPA optimal negative d-axis current for salient LA8308 (Ld < Lq) within active_current_limit_.
  last_id_cmd_ = mtpa_enabled_
                     ? sl_ctrl::computeMtpaId(iq_target_a, psi_m, ld, lq, sl_cfg::kMtpaMaxNegIdA,
                                              active_current_limit_)
                     : 0.0f;
  motor_.feed_forward_current = {last_id_cmd_, 0.0f};
  motor_.current_limit = active_current_limit_;
  motor_.PID_velocity.limit = active_current_limit_;
}

void SlDrive::applyOpenLoopLimits(float motor_rad_s) {
  (void)motor_rad_s;
  // In SimpleFOC velocity_openloop (+q forced I/f), rotor flux sits near +90 deg so avoid injecting
  // rotor-frame BEMF FF into forced q-axis; apply inverter-output dead-time compensation only.
  float vd_ff = 0.0f;
  float vq_ff = 0.0f;
  if (sl_cfg::kEnableOutputDeadTimeComp) {
    const sl_ctrl::DqFeedForward dt_comp = sl_ctrl::computeDeadTimeDqComp(
        motor_.current.d, motor_.current.q, motor_.electrical_angle, currentDeadTimeVolts(),
        sl_cfg::kDeadTimeCurrentThreshA);
    const float ff_cap = user_voltage_limit_ * 0.5f;
    vd_ff = sl_ctrl::clampValue(dt_comp.vd_v, -ff_cap, ff_cap);
    vq_ff = sl_ctrl::clampValue(dt_comp.vq_v, -ff_cap, ff_cap);
  }
  motor_.feed_forward_voltage = {vd_ff, vq_ff};
  motor_.feed_forward_current = {0.0f, 0.0f};
  last_id_cmd_ = 0.0f;
  const float pid_q_lim = user_voltage_limit_ - fabsf(vq_ff);
  const float pid_d_lim = user_voltage_limit_ - fabsf(vd_ff);
  motor_.PID_current_q.limit = pid_q_lim > 0.25f ? pid_q_lim : 0.25f;
  motor_.PID_current_d.limit = pid_d_lim > 0.25f ? pid_d_lim : 0.25f;
  motor_.current_limit = active_current_limit_;
  motor_.PID_velocity.limit = active_current_limit_;
}

void SlDrive::setSharedEnableForBenchOp(bool high) {
#if FOC_DUAL_CHANNEL
  digitalWrite(sl_cfg::kSharedEnablePin, high ? HIGH : LOW);
#else
  (void)high;
#endif
}

bool SlDrive::autoTuneCurrentController(float bw_hz_override) {
  const float loop_hz = measuredLoopFocHz();
  float bw_hz = sl_cfg::kCurrentBwDefaultHz;
  if (bw_hz_override > 0.0f && std::isfinite(bw_hz_override)) {
    bw_hz = sl_ctrl::clampValue(bw_hz_override, sl_cfg::kCurrentBwMinHz, sl_cfg::kCurrentBwMaxHz);
  } else if (loop_hz > 500.0f) {
    bw_hz = sl_ctrl::clampValue(loop_hz * sl_cfg::kCurrentBwRatioOfLoopFoc,
                                sl_cfg::kCurrentBwMinHz, sl_cfg::kCurrentBwMaxHz);
  }
  const int rc = motor_.tuneCurrentController(bw_hz);
  if (rc != 0) {
    Serial.print(F("#ERR tuneCurrentController failed code="));
    Serial.print(rc);
    Serial.print(F(" bw_hz="));
    Serial.print(bw_hz, 1);
    Serial.print(F(" loop_hz="));
    Serial.println(loop_hz, 0);
    return false;
  }
  motor_.PID_current_q.output_ramp = sl_cfg::kPidCurrentRampVps;
  motor_.PID_current_d.output_ramp = sl_cfg::kPidCurrentRampVps;
  if (last_out_.closed_loop) {
    applyClosedLoopLimits(last_iq_cmd_);
  } else {
    applyOpenLoopLimits(last_out_.motor_target_rad_s);
  }
  Serial.print(F("#TUNE_CUR OK bw="));
  Serial.print(bw_hz, 1);
  Serial.print(F("Hz (loopFOC="));
  Serial.print(loop_hz, 0);
  Serial.print(F("Hz) Pq="));
  Serial.print(motor_.PID_current_q.P, 4);
  Serial.print(F(" Iq="));
  Serial.print(motor_.PID_current_q.I, 1);
  Serial.print(F(" Tf="));
  Serial.println(motor_.LPF_current_q.Tf, 5);
  return true;
}

void SlDrive::beginDriver(bool park_inactive_pins) {
  SimpleFOCDebug::enable(&Serial);

  // M0 and M1 share GPIO12 ENABLE; in 1ch mode park the inactive channel's PWM pins LOW.
  if (park_inactive_pins) {
    pinMode(sl_cfg::kInactivePins.pwm_a, OUTPUT);
    pinMode(sl_cfg::kInactivePins.pwm_b, OUTPUT);
    pinMode(sl_cfg::kInactivePins.pwm_c, OUTPUT);
    digitalWrite(sl_cfg::kInactivePins.pwm_a, LOW);
    digitalWrite(sl_cfg::kInactivePins.pwm_b, LOW);
    digitalWrite(sl_cfg::kInactivePins.pwm_c, LOW);
  }

  driver_.voltage_power_supply = sl_cfg::kSupplyVolts;
  driver_.voltage_limit = sl_cfg::kDriverVoltageLimitV;
  driver_.init();
  motor_.linkDriver(&driver_);

  cs_.linkDriver(&driver_);
  cs_.init();
  motor_.linkCurrentSense(&cs_);

#if USE_SENSORLESS_OBSERVER
  observer_.init();
  // Link ONLY the flux observer; NEVER link the 1/20 wheel-side AS5600 to motor_.
  motor_.linkSensor(&observer_);
  recomputeObserverFluxLinkage();
#endif

  motor_.torque_controller = TorqueControlType::foc_current;
  motor_.controller = MotionControlType::velocity_openloop;
  motor_.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor_.modulation_centered = 1;
  motor_.motion_downsample = sl_cfg::kMotionDownsample;
  motor_.current_limit = openloop_current_;
  motor_.voltage_limit = user_voltage_limit_;
  motor_.velocity_limit = sl_cfg::kMaxMotorRps * _2PI;
  motor_.voltage_sensor_align = sl_cfg::kAlignVoltageV;
  // Flux observer estimates electrical angle directly; pre-set zero/direction so initFOC skips sensor align.
  motor_.zero_electric_angle = 0.0f;
  motor_.sensor_direction = Direction::CW;

  // Load per-channel NVS calibration if previously saved via 'Q'.
  sl_store::ChannelCalibration cal;
  cal.pole_pairs = motor_.pole_pairs;
  cal.r_ph_ohms = motor_.phase_resistance;
  cal.ld_h = sl_cfg::kDefaultLdH;
  cal.lq_h = sl_cfg::kDefaultLqH;
  cal.kv_rating = motor_.KV_rating;
  cal.v_deadtime_v = sl_cfg::kDeadTimeVoltsDefault;
  cal.ortega_gain_rad_s = sl_cfg::kOrtegaGainRadS;
  cal.current_limit_a = user_current_limit_;
  cal.voltage_limit_v = user_voltage_limit_;
  cal.openloop_current_a = openloop_current_;
  cal.max_bus_current_a = max_bus_current_a_;
  cal.invert_wheel = board_.invertWheelEncoder();
  if (sl_store::loadChannelCalibration(channel_id_, cal)) {
    motor_.pole_pairs = cal.pole_pairs;
    motor_.phase_resistance = cal.r_ph_ohms;
    motor_.phase_inductance = cal.lq_h;
    motor_.axis_inductance = {cal.ld_h, cal.lq_h};
    motor_.KV_rating = cal.kv_rating;
    user_current_limit_ = cal.current_limit_a;
    user_voltage_limit_ = cal.voltage_limit_v;
    openloop_current_ = cal.openloop_current_a;
    max_bus_current_a_ = cal.max_bus_current_a;
    motor_.voltage_limit = user_voltage_limit_;
    motor_.current_limit = openloop_current_;
    active_current_limit_ = openloop_current_;
    board_.setInvertWheelEncoder(cal.invert_wheel);
    v_deadtime_v_ = cal.v_deadtime_v;
#if USE_SENSORLESS_OBSERVER
    observer_.setDeadTimeVolts(cal.v_deadtime_v);
    observer_.setOrtegaGain(cal.ortega_gain_rad_s);
#endif
    Serial.print(F("#NVS_LOADED ch="));
    Serial.println(pins_.name);
  }

  // Call motor_.init() before gain tuning because BLDCMotor::init() overwrites controller limits
  // via updateCurrentLimit()/updateVoltageLimit() and briefly enables the driver.
  motor_.init();
  motor_.disable();
  applyGains();
  autoTuneCurrentController(sl_cfg::kCurrentBwDefaultHz);

}

void SlDrive::alignIfPowered() {
  if (!vinTooLowToStart()) {
    ensureCurrentSenseAligned();
  } else {
    Serial.println(F("#NOTE VIN below UVLO at boot; CS alignment deferred until 12V is applied."));
  }
  printStatus();
}

void SlDrive::begin(bool park_inactive_pins) {
  beginDriver(park_inactive_pins);
  alignIfPowered();
}

bool SlDrive::ensureCurrentSenseAligned(bool peer_active) {
  if (cs_aligned_) return true;
  if (peer_active) {
    Serial.print(F("#ERR align M"));
    Serial.print(channel_id_);
    Serial.println(F(" while peer idle (send S then C)"));
    return false;
  }
  if (vinTooLowToStart()) {
    Serial.print(F("#ERR VIN too low ("));
    Serial.print(board_.vinVolts(), 2);
    Serial.println(F(" V below profile UVLO)"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.print(F("#ERR VIN too high ("));
    Serial.print(board_.vinVolts(), 2);
    Serial.println(F(" V above profile OVP)"));
    return false;
  }
  motor_.voltage_sensor_align = sl_cfg::kAlignVoltageV;
  motor_.zero_electric_angle = 0.0f;
  motor_.sensor_direction = Direction::CW;
  setSharedEnableForBenchOp(true);
  motor_.enable();
  const int res = motor_.initFOC();
  motor_.disable();
  setSharedEnableForBenchOp(false);
  resetObserver();
  clearRuntimeOutputs();
  cs_aligned_ = (res != 0);
  Serial.println(cs_aligned_ ? F("#CS_ALIGN OK") : F("#ERR CS_ALIGN FAILED (check shunt/wiring)"));
  return cs_aligned_;
}

float SlDrive::readPhaseCurrentMax(PhaseCurrent_s& out_raw) {
  out_raw = cs_.getPhaseCurrents();
  return sl_ctrl::computePeakPhaseCurrent(out_raw.a, out_raw.b);
}

bool SlDrive::checkOverCurrent(uint32_t now_ms, float peak_a) {
  const bool hard_active = !std::isfinite(peak_a) || peak_a >= sl_cfg::kHardOcTripAmps;
  if (hard_oc_db_.update(now_ms, hard_active, sl_cfg::kHardOcTripMs)) {
    fault_code_ = sl_proto::kFaultOverCurrent;
    emergencyStop("OC_HARD (>3.15A, near +/-3.3A INA240 clip)", sl_proto::kFaultOverCurrent);
    return false;
  }

  const bool soft_active = !std::isfinite(peak_a) || peak_a >= sl_cfg::kOcTripAmps;
  if (oc_db_.update(now_ms, soft_active, sl_cfg::kOcTripMs)) {
    fault_code_ = sl_proto::kFaultOverCurrent;
    emergencyStop("OC_TRIP (>2.95A / 50ms)", sl_proto::kFaultOverCurrent);
    return false;
  }
  return true;
}

bool SlDrive::vinTooLowToStart() const {
  const float v = board_.vinVolts();
  return !std::isfinite(v) || v < power_profile_.vin_uvlo_trip_v;
}

bool SlDrive::vinOvervoltage() const {
  const float v = board_.vinVolts();
  return !std::isfinite(v) || v >= power_profile_.vin_ovp_hard_v;
}

bool SlDrive::checkVinRun(uint32_t now_ms) {
  const float vin = board_.vinVolts();
  const bool low = !std::isfinite(vin) || vin < power_profile_.vin_uvlo_trip_v;
  if (low) {
    if (!vin_low_) {
      vin_low_ = true;
      vin_low_since_ms_ = now_ms;
    } else if (static_cast<uint32_t>(now_ms - vin_low_since_ms_) >= power_profile_.vin_uvlo_ms) {
      fault_code_ = sl_proto::kFaultVoltage;
      emergencyStop("VIN_LOW (UVLO)", sl_proto::kFaultVoltage);
      return false;
    }
  } else {
    vin_low_ = false;
  }

  const bool high = !std::isfinite(vin) || vin > power_profile_.vin_ovp_hard_v;
  if (high) {
    if (!vin_high_) {
      vin_high_ = true;
      vin_high_since_ms_ = now_ms;
    } else if (static_cast<uint32_t>(now_ms - vin_high_since_ms_) >= power_profile_.vin_ovp_ms) {
      fault_code_ = sl_proto::kFaultVoltage;
      emergencyStop("VIN_OVP", sl_proto::kFaultVoltage);
      return false;
    }
  } else {
    vin_high_ = false;
  }
  return true;
}

void SlDrive::setPowerProfile(uint8_t profile_code) {
  power_profile_ = sl_cfg::ProfileByCode(profile_code);
  max_bus_current_a_ = power_profile_.max_bus_current_a;
  user_current_limit_ = std::min(user_current_limit_, power_profile_.phase_current_limit_a);
  Serial.print(F("#PROFILE "));
  Serial.println(power_profile_.name);
}

void SlDrive::setMtpaEnabled(bool enabled) {
  mtpa_enabled_ = enabled;
  Serial.print(F("#MTPA "));
  Serial.println(enabled ? 1 : 0);
}

bool SlDrive::runStep1CurrentSenseCheck() {
  if (faulted()) {
    Serial.println(F("#ERR fault latched; send S to clear"));
    return false;
  }
  if (vinTooLowToStart()) {
    Serial.println(F("#ERR VIN below UVLO; power 12V rail first"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.println(F("#ERR VIN >= OVP; check 12V rail"));
    return false;
  }
  stop();
  Serial.println(F("#STEP1 Current-sense zero-offset & 3-phase split probe"));

  setSharedEnableForBenchOp(true);
  motor_.enable();
  driver_.setPwm(0.0f, 0.0f, 0.0f);
  delay(80);

  float off_a = 0.0f, off_b = 0.0f;
  for (int i = 0; i < 64; ++i) {
    const PhaseCurrent_s c = cs_.getPhaseCurrents();
    off_a += c.a;
    off_b += c.b;
    delay(1);
  }
  off_a /= 64.0f;
  off_b /= 64.0f;
  Serial.print(F("#STEP1 ZERO_OFFSET ia="));
  Serial.print(off_a, 3);
  Serial.print(F(" A ib="));
  Serial.print(off_b, 3);
  Serial.println(F(" A (expect near 0.00 A)"));

  const char phase_names[3] = {'A', 'B', 'C'};
  for (int ph = 0; ph < 3; ++ph) {
    driver_.setPwm(ph == 0 ? sl_cfg::kProbeVoltageV : 0.0f,
                   ph == 1 ? sl_cfg::kProbeVoltageV : 0.0f,
                   ph == 2 ? sl_cfg::kProbeVoltageV : 0.0f);
    // Poll OC continuously during the 150 ms settle window instead of a blind delay(150).
    for (int s = 0; s < 75; ++s) {
      PhaseCurrent_s settle_raw{};
      const float settle_peak = readPhaseCurrentMax(settle_raw);
      if (!std::isfinite(settle_peak) || settle_peak >= sl_cfg::kHardOcTripAmps) {
        driver_.setPwm(0.0f, 0.0f, 0.0f);
        setSharedEnableForBenchOp(false);
        emergencyStop("STEP1_OC (>3.15A)", sl_proto::kFaultOverCurrent);
        return false;
      }
      delay(2);
    }
    float ia = 0.0f, ib = 0.0f;
    for (int i = 0; i < 50; ++i) {
      PhaseCurrent_s raw{};
      const float peak = readPhaseCurrentMax(raw);
      if (!std::isfinite(peak) || peak >= sl_cfg::kHardOcTripAmps) {
        driver_.setPwm(0.0f, 0.0f, 0.0f);
        setSharedEnableForBenchOp(false);
        emergencyStop("STEP1_OC (>3.15A)", sl_proto::kFaultOverCurrent);
        return false;
      }
      ia += raw.a;
      ib += raw.b;
      delay(2);
    }
    driver_.setPwm(0.0f, 0.0f, 0.0f);
    delay(120);
    ia /= 50.0f;
    ib /= 50.0f;
    const float ic = -(ia + ib);
    Serial.print(F("#STEP1 DRIVE_"));
    Serial.print(phase_names[ph]);
    Serial.print(F(" @"));
    Serial.print(sl_cfg::kProbeVoltageV, 2);
    Serial.print(F("V ia="));
    Serial.print(ia, 3);
    Serial.print(F(" ib="));
    Serial.print(ib, 3);
    Serial.print(F(" ic_est="));
    Serial.print(ic, 3);
    Serial.print(F(" ratio(|ia/ib|)="));
    Serial.println(fabsf(ib) > 0.02f ? fabsf(ia / ib) : 0.0f, 2);
  }

  motor_.disable();
  setSharedEnableForBenchOp(false);
  Serial.println(F("#STEP1 DONE (driven phase should be ~2x each return phase, peak < 3.3A)"));
  return true;
}

bool SlDrive::runStep2CharacteriseMotor(float voltage_v) {
  if (!std::isfinite(voltage_v)) {
    Serial.println(F("#ERR STEP2 invalid voltage"));
    return false;
  }
  if (faulted()) {
    Serial.println(F("#ERR fault latched; send S to clear"));
    return false;
  }
  stop();
  if (vinTooLowToStart()) {
    Serial.println(F("#ERR VIN below UVLO; power 12V rail first"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.println(F("#ERR VIN >= OVP; check 12V rail"));
    return false;
  }
  if (!ensureCurrentSenseAligned()) return false;

  const float v = sl_ctrl::clampValue(voltage_v, sl_cfg::kCharVoltageMinV, sl_cfg::kCharVoltageMaxV);
  Serial.print(F("#STEP2 Running motor.characteriseMotor("));
  Serial.print(v, 2);
  Serial.println(F(" V) ... keep rotor stationary"));

  const float prev_r_ph = motor_.phase_resistance;
  const float prev_l_ph = motor_.phase_inductance;
  const auto prev_axis_l = motor_.axis_inductance;
  motor_.voltage_limit = std::min(user_voltage_limit_, sl_cfg::kVoltageLimitMaxV);
  setSharedEnableForBenchOp(true);
  motor_.enable();
  const int rc = motor_.characteriseMotor(v);
  motor_.disable();
  setSharedEnableForBenchOp(false);
  motor_.voltage_limit = user_voltage_limit_;

  if (rc != 0) {
    motor_.phase_resistance = prev_r_ph;
    motor_.phase_inductance = prev_l_ph;
    motor_.axis_inductance = prev_axis_l;
    Serial.print(F("#ERR STEP2 characteriseMotor failed, code="));
    Serial.println(rc);
    return false;
  }

  // SimpleFOC 2.4.0 characteriseMotor() stores line-to-line (2 * R_ph) in phase_resistance.
  // MXLEMMINGObserverSensor and tuneCurrentController() use phase-to-neutral R_ph and Lq.
  const float r_ll = motor_.phase_resistance;
  if (!std::isfinite(r_ll) || r_ll <= 0.0f) {
    motor_.phase_resistance = prev_r_ph;
    motor_.phase_inductance = prev_l_ph;
    motor_.axis_inductance = prev_axis_l;
    Serial.println(F("#ERR STEP2 invalid R_ll from characteriseMotor"));
    return false;
  }
  const float r_ph = r_ll * 0.5f;
  motor_.phase_resistance = r_ph;
  if (std::isfinite(motor_.axis_inductance.q) && motor_.axis_inductance.q > 0.0f) {
    motor_.phase_inductance = motor_.axis_inductance.q;
  } else {
    motor_.axis_inductance.q = prev_axis_l.q;
    if (!std::isfinite(motor_.phase_inductance) || motor_.phase_inductance <= 0.0f) {
      motor_.phase_inductance = prev_l_ph;
    }
  }
  if (!std::isfinite(motor_.axis_inductance.d) || motor_.axis_inductance.d <= 0.0f) {
    motor_.axis_inductance.d = prev_axis_l.d;
  }
  const float l_ph = motor_.phase_inductance;
  recomputeObserverFluxLinkage();
  autoTuneCurrentController();

  Serial.print(F("#STEP2 OK R_ll="));
  Serial.print(r_ll, 4);
  Serial.print(F(" ohm -> R_ph="));
  Serial.print(r_ph, 4);
  Serial.print(F(" ohm, L_ph(Lq)="));
  Serial.print(l_ph * 1000.0f, 4);
  Serial.print(F(" mH (Ld="));
  Serial.print(motor_.axis_inductance.d * 1000.0f, 4);
  Serial.print(F(" Lq="));
  Serial.print(motor_.axis_inductance.q * 1000.0f, 4);
  Serial.println(F(" mH)"));

  if (r_ph < sl_cfg::kExpectedRphMinOhms || r_ph > sl_cfg::kExpectedRphMaxOhms ||
      l_ph < sl_cfg::kExpectedLphMinH || l_ph > sl_cfg::kExpectedLphMaxH) {
    Serial.println(F("#WARN STEP2 outside LA8308 KV90 expected range (R_ph 0.06-0.18 ohm, L_ph 0.040-0.100 mH)"));
  }
  return true;
}

bool SlDrive::runStep3NoLoadMotorRps(float motor_rps, bool peer_active) {
  if (!std::isfinite(motor_rps)) {
    Serial.println(F("#ERR invalid motor_rps"));
    return false;
  }
  if (faulted()) {
    Serial.println(F("#ERR fault latched; send S to clear"));
    return false;
  }
  const float clamped = sl_ctrl::clampValue(motor_rps, -sl_cfg::kMaxMotorRps, sl_cfg::kMaxMotorRps);
  const float target_rad_s = clamped * _2PI;
  if (fabsf(target_rad_s) < 0.5f) {
    outer_loop_enabled_ = false;
    cmd_motor_rad_s_ = 0.0f;
    Serial.println(F("#STEP3 cmd_motor=0.00 rps (STOP)"));
    return true;
  }
  if (!motor_.enabled && vinTooLowToStart()) {
    Serial.println(F("#ERR VIN below UVLO; power 12V rail first"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.println(F("#ERR VIN >= OVP; check 12V rail"));
    return false;
  }
  if (!ensureCurrentSenseAligned(peer_active)) return false;
  outer_loop_enabled_ = false;
  cmd_motor_rad_s_ = target_rad_s;
  Serial.print(F("#STEP3 cmd_motor="));
  Serial.print(clamped, 2);
  Serial.println(F(" rps (outer AS5600 loop OFF)"));
  return true;
}

bool SlDrive::runStep4WheelRps(float wheel_rps, bool peer_active) {
  if (!std::isfinite(wheel_rps)) {
    Serial.println(F("#ERR invalid wheel_rps"));
    return false;
  }
  if (faulted()) {
    Serial.println(F("#ERR fault latched; send S to clear"));
    return false;
  }
  const float clamped_wheel =
      sl_ctrl::clampValue(wheel_rps, -sl_cfg::kMaxWheelRps, sl_cfg::kMaxWheelRps);
  const float target_rad_s = clamped_wheel * sl_cfg::kGearRatio * _2PI;
  if (fabsf(target_rad_s) < 0.5f) {
    outer_loop_enabled_ = false;
    cmd_motor_rad_s_ = 0.0f;
    Serial.println(F("#STEP4 cmd_wheel=0.000 rps (STOP)"));
    return true;
  }
  if (!motor_.enabled && vinTooLowToStart()) {
    Serial.println(F("#ERR VIN below UVLO; power 12V rail first"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.println(F("#ERR VIN >= OVP; check 12V rail"));
    return false;
  }
  if (!ensureCurrentSenseAligned(peer_active)) return false;
  if (!board_.as5600Ok()) {
    board_.updateWheelEncoder(millis());
  }
  if (!board_.as5600Ok()) {
    Serial.println(F("#ERR STEP4 AS5600 not responding on I2C"));
    return false;
  }
  warnAs5600MagnetIfNeeded();
  outer_loop_enabled_ = true;
  cmd_motor_rad_s_ = target_rad_s;
  Serial.print(F("#STEP4 cmd_wheel="));
  Serial.print(clamped_wheel, 3);
  Serial.print(F(" rps (motor="));
  Serial.print(clamped_wheel * sl_cfg::kGearRatio, 2);
  Serial.println(F(" rps, outer AS5600 PI ON)"));
  return true;
}

bool SlDrive::calibrateCurrentSense() {
  if (faulted()) {
    Serial.println(F("#ERR fault latched; send S to clear"));
    return false;
  }
  cs_aligned_ = false;
  const bool ok = ensureCurrentSenseAligned(false);
#if FOC_DUAL_CHANNEL
  Serial.print(F("#M"));
  Serial.print(channel_id_);
  Serial.println(ok ? F(" CAL_OK") : F(" CAL_FAIL"));
#else
  Serial.println(ok ? F("#CAL_OK") : F("#CAL_FAIL"));
#endif
  return ok;
}

bool SlDrive::runBridgeMotorRps(float motor_rps, bool peer_active) {
  if (!std::isfinite(motor_rps)) return false;
  if (faulted()) return false;
  const float clamped = sl_ctrl::clampValue(motor_rps, -sl_cfg::kMaxMotorRps, sl_cfg::kMaxMotorRps);
  const float target_rad_s = clamped * _2PI;
  if (fabsf(clamped) < 0.01f) {
    outer_loop_enabled_ = false;
    cmd_motor_rad_s_ = 0.0f;
    return true;
  }
  if (!motor_.enabled && vinTooLowToStart()) {
    Serial.println(F("#ERR VIN below UVLO; power 12V rail first"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.println(F("#ERR VIN >= OVP; check 12V rail"));
    return false;
  }
  if (!ensureCurrentSenseAligned(peer_active)) return false;
  outer_loop_enabled_ = board_.as5600Ok();
  if (outer_loop_enabled_) {
    warnAs5600MagnetIfNeeded();
  }
  cmd_motor_rad_s_ = target_rad_s;
  return true;
}

void SlDrive::stop() {
  cmd_motor_rad_s_ = 0.0f;
  outer_loop_enabled_ = false;
  as5600_lost_active_ = false;
  motor_.disable();
  motor_.controller = MotionControlType::velocity_openloop;
  motor_.voltage_limit = user_voltage_limit_;
  motor_.current_limit = openloop_current_;
  active_current_limit_ = openloop_current_;
  resetObserver();
  clearRuntimeOutputs();
  sm_.reset();
  last_out_ = sl_ctrl::StateOutput{};
}

void SlDrive::emergencyStop(const char* reason, uint8_t fault_code) {
  fault_code_ = fault_code;
  cmd_motor_rad_s_ = 0.0f;
  outer_loop_enabled_ = false;
  motor_.disable();
  setSharedEnableForBenchOp(false);
  motor_.controller = MotionControlType::velocity_openloop;
  resetObserver();
  clearRuntimeOutputs();
  sm_.latchExternalFault();
  last_out_ = sl_ctrl::StateOutput{};
  last_out_.state = sl_ctrl::DriveState::FAULT;
  Serial.print(F("#FAULT "));
  Serial.println(reason != nullptr ? reason : "UNKNOWN");
}

void SlDrive::clearFault() {
  sm_.clearFault();
  oc_db_.reset();
  hard_oc_db_.reset();
  thermal_guard_.reset();
  thermal_scale_ = 1.0f;
  thermal_fault_active_ = false;
  as5600_lost_active_ = false;
  vin_low_ = false;
  vin_high_ = false;
  fault_code_ = sl_proto::kFaultNone;
  last_out_ = sl_ctrl::StateOutput{};
  last_out_.state = sl_ctrl::DriveState::IDLE;
  Serial.println(F("#FAULT_CLEARED"));
}


void SlDrive::poll(bool peer_active) {
  const uint32_t now_ms = millis();

  // Read wheel-side AS5600 (lock-free from Core 0 task), guide observer PLL, check VIN, and step state machine at 100 Hz.
  if (static_cast<uint32_t>(now_ms - last_outer_ms_) >= sl_cfg::kOuterLoopPeriodMs) {
    last_outer_ms_ = now_ms;
    if (!board_.backgroundTaskRunning()) {
      board_.updateWheelEncoder(now_ms);
      board_.updateVin();
    }
    const float vin_v = board_.vinVolts();
#if USE_SENSORLESS_OBSERVER
    observer_.setEncoderGuidance(board_.wheelVelocityRadS(), board_.as5600Ok());
    observer_.setVinScale(vin_v / sl_cfg::kSupplyVolts);
#endif
    if (motor_.enabled && !checkVinRun(now_ms)) return;
    const float phase_rms = std::isfinite(last_peak_a_) ? last_peak_a_ * 0.70710678f : 0.0f;
    const sl_ctrl::ThermalUpdate thermal =
        thermal_guard_.update(phase_rms, static_cast<float>(sl_cfg::kOuterLoopPeriodMs) * 1e-3f);
    thermal_scale_ = thermal.current_scale;
    if (thermal.trip) {
      if (!thermal_fault_active_) {
        thermal_fault_active_ = true;
        fault_code_ = sl_proto::kFaultThermalI2t;
        emergencyStop("THERMAL_I2T", sl_proto::kFaultThermalI2t);
      }
      return;
    }
    thermal_fault_active_ = false;

    // Wheel AS5600 disconnection: I2C reads failing for longer than the grace period while the
    // outer loop is expected -> fail closed instead of silently running open-loop without odom.
    if (outer_loop_enabled_ && motor_.enabled && !board_.as5600Ok()) {
      if (!as5600_lost_active_) {
        as5600_lost_active_ = true;
        as5600_lost_since_ms_ = now_ms;
      } else if (static_cast<uint32_t>(now_ms - as5600_lost_since_ms_) >=
                 sl_cfg::kAs5600LostFaultMs) {
        fault_code_ = sl_proto::kFaultSensor;
        emergencyStop("AS5600_LOST", sl_proto::kFaultSensor);
        return;
      }
    } else {
      as5600_lost_active_ = false;
    }

    sl_ctrl::StateInput in;
    in.now_ms = now_ms;
    float eff_cmd = cmd_motor_rad_s_;
    // Apply cooperative peer slowdown only when THIS wheel is already in closed-loop so two wheels
    // starting up together in OPENLOOP_RAMP never deadlock each other below handoff speed.
    if (last_out_.closed_loop && peer_speed_scale_ < 0.999f) {
      const float scaled = cmd_motor_rad_s_ * peer_speed_scale_;
      const float min_keep = sl_cfg::kClosedLoopMinRadS + 2.0f;
      if (fabsf(cmd_motor_rad_s_) > min_keep && fabsf(scaled) < min_keep) {
        eff_cmd = (cmd_motor_rad_s_ >= 0.0f) ? min_keep : -min_keep;
      } else {
        eff_cmd = scaled;
      }
    }
    in.cmd_motor_rad_s = eff_cmd;
    in.observer_rad_s = last_obs_vel_;
    in.wheel_meas_rad_s = board_.wheelVelocityRadS();
    in.phase_err_rad = last_phase_err_rad_;
    in.phase_valid = phase_valid_;
#if USE_SENSORLESS_OBSERVER
    in.flux_norm_ratio = observer_.core().fluxRatio();
#else
    in.flux_norm_ratio = 1.0f;
#endif
    in.id_meas_a = motor_.current.d;
    in.decel_slew_rad_s2 = power_profile_.decel_slew_rad_s2;
    in.openloop_current_max_a = openloop_current_;
    in.active_power_w = if_damper_.activePowerW();
    in.flux_linkage_wb =
        sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(motor_.KV_rating, motor_.pole_pairs);
    in.pole_pairs = motor_.pole_pairs;
    in.outer_loop_enabled = outer_loop_enabled_;
    in.as5600_ok = board_.as5600Ok();
    in.use_observer = (USE_SENSORLESS_OBSERVER != 0);

    const sl_ctrl::StateOutput out = sm_.step(in);
    if (out.state_changed) {
      Serial.print(F("#STATE "));
      Serial.println(sl_ctrl::driveStateName(out.state));
      if (out.state == sl_ctrl::DriveState::ALIGN_LOCK) {
        resetObserver();
        // Avoid 17 ms blocking IPD while the peer channel is actively running loopFOC in 2ch mode.
        if (sl_cfg::kEnablePulseIpdDefault && !ipd_ran_for_start_ && !peer_active) {
          ipd_ran_for_start_ = true;
          runPulseIpd(false);
          if (faulted()) {
            return;
          }
        }
      }
    }
    if (out.desync_fallback_triggered) {
      Serial.println(F("#DESYNC_FALLBACK -> I/f"));
    } else if (out.soft_fallback_triggered) {
      Serial.println(F("#SOFT_FALLBACK -> I/f"));
    }
    if (out.observer_lock_slow) {
      Serial.println(F("#WARN observer not locked after 15s of I/f (check R/L/KV or loopFOC Hz)"));
    }
    if (out.resync_triggered) {
      Serial.print(F("#RESYNC attempt="));
      Serial.println(out.resync_count);
    }
    if (out.state == sl_ctrl::DriveState::FAULT && last_out_.state != sl_ctrl::DriveState::FAULT) {
      fault_code_ = sl_ctrl::faultCodeForReason(out.fault);
      cmd_motor_rad_s_ = 0.0f;
      outer_loop_enabled_ = false;
      Serial.print(F("#FAULT state_machine code="));
      Serial.println(static_cast<int>(out.fault));
    }

    if (!out.motor_enabled) {
      if (motor_.enabled || out.state == sl_ctrl::DriveState::FAULT) {
        motor_.disable();
        motor_.controller = MotionControlType::velocity_openloop;
        resetObserver();
        clearRuntimeOutputs();
      }
    } else {
      const float v_mag = hypotf(motor_.voltage.q, motor_.voltage.d);
      const float i_mag = hypotf(motor_.current.q, motor_.current.d);
      last_bus_current_est_ =
          (std::isfinite(vin_v) && vin_v > 1.0f && std::isfinite(v_mag) && std::isfinite(i_mag))
              ? (v_mag * i_mag * sl_cfg::kBusPowerMarginFactor / vin_v)
              : 0.0f;

      const float prev_active_cur = active_current_limit_;
      const float requested_cur = out.closed_loop ? user_current_limit_ : out.openloop_current_a;
      active_current_limit_ =
          sl_ctrl::computeEffectiveCurrentLimit(requested_cur * thermal_scale_, v_mag, vin_v,
                                                max_bus_current_a_, power_profile_);
      // Regenerative OVP foldback: taper braking current smoothly above 13.0 V before hitting 14.5 V OVP.
      // Use signed electrical power (Vq*Iq + Vd*Id < 0) so regen is detected accurately in both
      // closed-loop and open-loop I/f (where forced open-loop Iq is always positive regardless of sign).
      const float p_elec =
          motor_.voltage.q * motor_.current.q + motor_.voltage.d * motor_.current.d;
      const bool regenerating = !std::isfinite(p_elec) || p_elec < 0.0f;
      if (regenerating &&
          (!std::isfinite(vin_v) || vin_v > power_profile_.vin_ovp_foldback_v)) {
        active_current_limit_ *= sl_ctrl::computeOvpRegenScale(vin_v, power_profile_);
      }

      // Closed-loop uses direct torque (foc_current) driven by DualFeedbackSpeedController
      // instead of a 3-loop cascade (AS5600 PI -> PID_velocity -> PID_current).
      const MotionControlType want_ctrl =
          out.closed_loop ? MotionControlType::torque : MotionControlType::velocity_openloop;
      if (motor_.controller != want_ctrl || !motor_.enabled) {
        const bool was_enabled = (motor_.enabled != 0);
        motor_.controller = want_ctrl;
        motor_.current_limit = active_current_limit_;
        motor_.PID_velocity.limit = active_current_limit_;
        motor_.voltage_limit = user_voltage_limit_;
        motor_.PID_velocity.reset();
        if (out.closed_loop) {
          // Reset 90-deg-rotated open-loop current integrators and preload DualFeedbackSpeedController
          // with the projected q-axis torque current for a bumpless handoff.
          motor_.PID_current_q.reset();
          motor_.PID_current_d.reset();
          const float handoff_iq = sl_ctrl::computeHandoffCurrentFf(
              prev_active_cur, last_phase_err_rad_, cmd_motor_rad_s_, active_current_limit_);
          dual_vel_ctrl_.reset(handoff_iq);
          last_iq_cmd_ = handoff_iq;
          last_dual_vel_us_ = micros();
          has_dual_vel_ts_ = true;
          applyClosedLoopLimits(last_iq_cmd_);
          motor_.shaft_velocity = last_obs_vel_;
        } else {
          dual_vel_ctrl_.reset(0.0f);
          last_iq_cmd_ = 0.0f;
          last_id_cmd_ = 0.0f;
          last_dual_vel_us_ = 0;
          has_dual_vel_ts_ = false;
          if_damper_.reset();
          last_damper_us_ = 0;
          has_damper_ts_ = false;
          motor_.feed_forward_current = {0.0f, 0.0f};
          applyOpenLoopLimits(out.motor_target_rad_s);
          if (was_enabled) {
            // Refresh protected open_loop_timestamp with 0 velocity so a <0.5 s closed-loop interval cannot jump shaft_angle.
            motor_.motion_cnt = sl_cfg::kMotionDownsample;
            motor_.move(0.0f);
#if USE_SENSORLESS_OBSERVER
            // Lead open-loop +q stator field ahead of rotor flux (theta_obs + dir*35 deg) so heavy
            // climbing load does not push the rotor backward during soft fallback.
            const float dir = cmd_motor_rad_s_ >= 0.0f ? 1.0f : -1.0f;
            const float target_elec =
                _normalizeAngle(observer_.electrical_angle - _PI_2 +
                                dir * sl_cfg::kFallbackLeadAngleRad);
            motor_.shaft_angle = target_elec / static_cast<float>(motor_.pole_pairs);
            motor_.electrical_angle = target_elec;
#endif
          }
        }
        if (!was_enabled) {
          motor_.enable();  // Resets all PIDs cleanly on cold start
        }
        motor_.motion_cnt = sl_cfg::kMotionDownsample;
        ctrl_downsample_cnt_ = sl_cfg::kMotionDownsample;
      } else {
        // Apply live 12 V 6 A constant-power cap, VIN foldback, MTPA, and dead-time FF every 100 Hz tick.
        if (out.closed_loop) {
          applyClosedLoopLimits(last_iq_cmd_);
        } else {
          applyOpenLoopLimits(out.motor_target_rad_s);
        }
      }
    }
    if (out.resync_triggered) {
      resync_telem_pending_ = true;
    }
    last_out_ = out;
  }

  if (!motor_.enabled) return;

  // Share a single ADC phase-current sample across observer_.update(), loopFOC(), and OC guard
  // so 1ch runs 2x analogRead/tick instead of 4x (and 2ch runs 4x instead of 8x).
  cs_.setCachingEnabled(true);
  cs_.invalidateCache();
  motor_.loopFOC();

  // Re-tune current loop once after warmup so 1ch/2ch modes use measured loopFOC() Hz
  // instead of staying pinned at the boot-time 150 Hz fallback.
  if (!cur_autotuned_from_meas_) {
    if (++foc_warmup_ticks_ >= 256u) {
      cur_autotuned_from_meas_ = true;
      autoTuneCurrentController(0.0f);
    }
  }

  const bool run_motion_ctrl = (++ctrl_downsample_cnt_ >= sl_cfg::kMotionDownsample);
  if (run_motion_ctrl) {
    ctrl_downsample_cnt_ = 0;
  }

  if (last_out_.closed_loop) {
    if (run_motion_ctrl) {
      const uint32_t now_us = micros();
      float dt_s = 0.001f;
      if (has_dual_vel_ts_) {
        const uint32_t dt_us = static_cast<uint32_t>(now_us - last_dual_vel_us_);
        if (dt_us > 0u && dt_us <= 0x80000000u) {
          dt_s = sl_ctrl::clampValue(static_cast<float>(dt_us) * 1e-6f, 1e-5f, 0.05f);
        }
      }
      last_dual_vel_us_ = now_us;
      has_dual_vel_ts_ = true;

      last_iq_cmd_ = dual_vel_ctrl_.update(last_out_.motor_target_rad_s, last_obs_vel_,
                                           board_.wheelVelocityRadS(),
                                           outer_loop_enabled_ && board_.as5600Ok(),
                                           active_current_limit_, dt_s);
      applyClosedLoopLimits(last_iq_cmd_);
    }
    motor_.shaft_velocity = last_obs_vel_;
    motor_.move(last_iq_cmd_);
  } else {
    float move_target = last_out_.motor_target_rad_s;
    if (fabsf(move_target) > 0.5f) {
      const uint32_t now_us = micros();
      float dt_s = 0.001f;
      if (has_damper_ts_) {
        const uint32_t dt_us = static_cast<uint32_t>(now_us - last_damper_us_);
        if (dt_us > 0u && dt_us <= 0x80000000u) {
          dt_s = sl_ctrl::clampValue(static_cast<float>(dt_us) * 1e-6f, 1e-5f, 0.05f);
        }
      }
      last_damper_us_ = now_us;
      has_damper_ts_ = true;
      const float r_eff = motor_.phase_resistance + sl_cfg::kExtraResistanceOhms;
      const float damp_delta =
          if_damper_.update(motor_.voltage.q, motor_.voltage.d, motor_.current.q, motor_.current.d,
                            r_eff, dt_s);
      const float max_rad_s = sl_cfg::kMaxMotorRps * _2PI;
      const float dir = (move_target >= 0.0f) ? 1.0f : -1.0f;
      move_target = sl_ctrl::clampValue(move_target + dir * damp_delta, -max_rad_s, max_rad_s);
    } else {
      if_damper_.reset();
      last_damper_us_ = 0;
      has_damper_ts_ = false;
    }
    if (run_motion_ctrl) {
      applyOpenLoopLimits(move_target);
    }
    motor_.move(move_target);
  }
  cs_.setCachingEnabled(false);

  // Check both DQ magnitude and cached raw phase currents on EVERY tick (0 extra ADC reads)
  // so raw phase OC spikes never have their debounce timer cleared on intermediate ticks.
  const float dq_peak = hypotf(motor_.current.q, motor_.current.d);
  last_phase_c_ = cs_.lastPhaseCurrents();
  const float raw_peak = sl_ctrl::computePeakPhaseCurrent(last_phase_c_.a, last_phase_c_.b);
  last_peak_a_ = (!std::isfinite(dq_peak) || !std::isfinite(raw_peak))
                     ? INFINITY
                     : (raw_peak > dq_peak ? raw_peak : dq_peak);
  if (!checkOverCurrent(now_ms, last_peak_a_)) return;

#if USE_SENSORLESS_OBSERVER
  if (last_out_.closed_loop) {
    // observer_.getVelocity() is already smoothed by the 2nd-order PLL; avoid calling
    // motor_.LPF_velocity() here because SimpleFOC's motor_.move() calls it internally.
    const float obs_vel = observer_.getVelocity();
    if (std::isfinite(obs_vel)) {
      last_obs_vel_ = obs_vel;
    }
    last_phase_err_rad_ = 0.0f;
    phase_valid_ = true;
  } else {
    const float raw_vel = observer_.getVelocity();
    if (std::isfinite(raw_vel)) {
      last_obs_vel_ = motor_.LPF_velocity(raw_vel);
    }
    last_phase_err_rad_ = sl_ctrl::wrapAnglePi(observer_.electrical_angle - motor_.electrical_angle);
    phase_valid_ = std::isfinite(last_phase_err_rad_);
  }
#endif
}

bool SlDrive::setPolePairs(int pp) {
  if (pp < 1 || pp > 50) return false;
  stop();
  motor_.pole_pairs = pp;
  recomputeObserverFluxLinkage();
  Serial.print(F("#POLE_PAIRS "));
  Serial.println(pp);
  return true;
}

bool SlDrive::setResistance(float ohms) {
  if (!std::isfinite(ohms) || ohms <= 0.01f || ohms > 20.0f) return false;
  stop();
  motor_.phase_resistance = ohms;
  recomputeObserverFluxLinkage();
  autoTuneCurrentController();
  Serial.print(F("#R_OHM "));
  Serial.println(ohms, 4);
  return true;
}

bool SlDrive::setInductanceMilliHenry(float mh) {
  if (!std::isfinite(mh) || mh <= 0.001f || mh > 100.0f) return false;
  stop();
  const float h = mh * 1e-3f;
  motor_.phase_inductance = h;
  motor_.axis_inductance.q = h;
  recomputeObserverFluxLinkage();
  autoTuneCurrentController();
  Serial.print(F("#L_MH "));
  Serial.println(mh, 4);
  return true;
}

bool SlDrive::setKvRating(float kv) {
  if (!std::isfinite(kv) || kv < 5.0f || kv > 5000.0f) return false;
  stop();
  motor_.KV_rating = kv;
  recomputeObserverFluxLinkage();
  Serial.print(F("#KV "));
  Serial.println(kv, 1);
  return true;
}

bool SlDrive::setCurrentLimit(float amps) {
  if (!std::isfinite(amps) || amps < sl_cfg::kCurrentLimitMinA ||
      amps > sl_cfg::kCurrentLimitMaxA) {
    Serial.println(F("#ERR L must be 0.5-2.5 A (below +/-3.3A INA240 clip)"));
    return false;
  }
  user_current_limit_ = amps;
  // In Plan B, L also updates the I/f ceiling so umeonigiri_foc_bridge's L command applies directly.
  if (USE_SENSORLESS_OBSERVER == 0) {
    openloop_current_ = sl_ctrl::clampValue(amps, sl_cfg::kOpenLoopCurrentMinA,
                                            sl_cfg::kOpenLoopCurrentMaxA);
  }
  if (motor_.enabled) {
    const float v_mag = hypotf(motor_.voltage.q, motor_.voltage.d);
    const float req = last_out_.closed_loop ? user_current_limit_ : openloop_current_;
    active_current_limit_ = sl_ctrl::computeEffectiveCurrentLimit(
        req, v_mag, board_.vinVolts(), max_bus_current_a_, power_profile_);
    if (last_out_.closed_loop) {
      applyClosedLoopLimits(last_iq_cmd_);
    } else {
      applyOpenLoopLimits(last_out_.motor_target_rad_s);
    }
  } else {
    active_current_limit_ = last_out_.closed_loop ? user_current_limit_ : openloop_current_;
    motor_.current_limit = active_current_limit_;
    motor_.PID_velocity.limit = active_current_limit_;
  }
  Serial.print(F("#CUR_LIM "));
  Serial.println(amps, 2);
  return true;
}

bool SlDrive::setVoltageLimit(float volts) {
  if (!std::isfinite(volts) || volts < sl_cfg::kVoltageLimitMinV ||
      volts > sl_cfg::kVoltageLimitMaxV) {
    Serial.println(F("#ERR V must be 1.0-8.0 V (default 5.5 V for 12V 6A)"));
    return false;
  }
  user_voltage_limit_ = volts;
  motor_.voltage_limit = volts;
  if (last_out_.closed_loop) {
    applyClosedLoopLimits(last_iq_cmd_);
  } else {
    applyOpenLoopLimits(last_out_.motor_target_rad_s);
  }
  Serial.print(F("#VOLT_LIM "));
  Serial.println(volts, 2);
  return true;
}

bool SlDrive::setOpenLoopCurrent(float amps) {
  if (!std::isfinite(amps) || amps < sl_cfg::kOpenLoopCurrentMinA ||
      amps > sl_cfg::kOpenLoopCurrentMaxA) {
    Serial.println(F("#ERR U must be 0.5-2.2 A"));
    return false;
  }
  openloop_current_ = amps;
  if (!last_out_.closed_loop) {
    if (motor_.enabled) {
      const float v_mag = hypotf(motor_.voltage.q, motor_.voltage.d);
      active_current_limit_ = sl_ctrl::computeEffectiveCurrentLimit(
          openloop_current_, v_mag, board_.vinVolts(), max_bus_current_a_, power_profile_);
      applyOpenLoopLimits(last_out_.motor_target_rad_s);
    } else {
      active_current_limit_ = openloop_current_;
      motor_.current_limit = openloop_current_;
    }
  }
  Serial.print(F("#OL_CUR "));
  Serial.println(amps, 2);
  return true;
}

bool SlDrive::setMaxBusCurrent(float amps) {
  if (!std::isfinite(amps) || amps < sl_cfg::kMaxBusCurrentMinA ||
      amps > sl_cfg::kMaxBusCurrentMaxA) {
    Serial.println(F("#ERR B must be 0.5-3.0 A (use 0.85 for 6WD 12V 6A, 2.5 for 1-wheel bench)"));
    return false;
  }
  max_bus_current_a_ = amps;
  Serial.print(F("#BUS_LIM "));
  Serial.print(amps, 2);
  Serial.println(F(" A/motor"));
  return true;
}

bool SlDrive::setDeadTimeVolts(float volts) {
  if (!std::isfinite(volts) || volts < sl_cfg::kDeadTimeVoltsMin ||
      volts > sl_cfg::kDeadTimeVoltsMax) {
    Serial.println(F("#ERR D must be 0.00-0.60 V"));
    return false;
  }
  v_deadtime_v_ = volts;
#if USE_SENSORLESS_OBSERVER
  observer_.setDeadTimeVolts(volts);
#endif
  Serial.print(F("#DEADTIME_V "));
  Serial.println(volts, 3);
  return true;
}

bool SlDrive::setOrtegaGain(float gain_rad_s) {
  if (!std::isfinite(gain_rad_s) || gain_rad_s < sl_cfg::kOrtegaGainMinRadS ||
      gain_rad_s > sl_cfg::kOrtegaGainMaxRadS) {
    Serial.println(F("#ERR G must be 100-5000 rad/s"));
    return false;
  }
#if USE_SENSORLESS_OBSERVER
  observer_.setOrtegaGain(gain_rad_s);
#endif
  Serial.print(F("#ORTEGA_GAIN "));
  Serial.println(gain_rad_s, 1);
  return true;
}

bool SlDrive::runPulseIpd(bool verbose) {
  if (faulted() || vinTooLowToStart() || vinOvervoltage()) return false;
  if (!ensureCurrentSenseAligned()) return false;

  const bool was_enabled = (motor_.enabled != 0);
  cs_.setCachingEnabled(false);
  if (!was_enabled) {
    setSharedEnableForBenchOp(true);
    motor_.enable();
  }

  float peaks[6] = {0.0f};
  for (int k = 0; k < 6; ++k) {
    const float theta = static_cast<float>(k) * (_2PI / 6.0f);
    motor_.setPhaseVoltage(0.0f, sl_cfg::kIpdPulseVoltageV, theta);
    delayMicroseconds(sl_cfg::kIpdPulseUs);
    const PhaseCurrent_s c = cs_.getPhaseCurrents();
    const float raw_peak = sl_ctrl::computePeakPhaseCurrent(c.a, c.b);
    if (!std::isfinite(raw_peak) || raw_peak >= sl_cfg::kHardOcTripAmps) {
      driver_.setPwm(0.0f, 0.0f, 0.0f);
      setSharedEnableForBenchOp(false);
      emergencyStop("IPD_OC (>3.15A)", sl_proto::kFaultOverCurrent);
      return false;
    }
    const ABCurrent_s ab = cs_.getABCurrents(c);
    peaks[k] = hypotf(ab.alpha, ab.beta);
    driver_.setPwm(0.0f, 0.0f, 0.0f);
    delayMicroseconds(sl_cfg::kIpdSettleUs);
  }
  if (!was_enabled) {
    motor_.disable();
    setSharedEnableForBenchOp(false);
  }

  const sl_ctrl::IpdResult res = sl_ctrl::computeIpdElectricalAngle(peaks);
  last_ipd_valid_ = res.valid;
  last_ipd_angle_rad_ = res.elec_angle_rad;
  if (res.valid) {
#if USE_SENSORLESS_OBSERVER
    observer_.resetState(res.elec_angle_rad, 0.0f);
#endif
    const float target_elec = _normalizeAngle(res.elec_angle_rad - _PI_2);
    motor_.shaft_angle = target_elec / static_cast<float>(motor_.pole_pairs);
    motor_.electrical_angle = target_elec;
  }

  if (verbose) {
    Serial.print(F("#IPD valid="));
    Serial.print(res.valid ? 1 : 0);
    Serial.print(F(" deg="));
    Serial.print(res.elec_angle_rad * (180.0f / _PI), 1);
    Serial.print(F(" conf="));
    Serial.print(res.confidence, 3);
    Serial.print(F(" peaks="));
    for (int k = 0; k < 6; ++k) {
      if (k > 0) Serial.print(',');
      Serial.print(peaks[k], 3);
    }
    Serial.println();
  }
  return res.valid;
}

bool SlDrive::runIdentifyFluxAndDeadTime() {
  if (faulted()) {
    Serial.println(F("#ERR fault latched; send S to clear"));
    return false;
  }
  stop();
  if (vinTooLowToStart()) {
    Serial.println(F("#ERR VIN below UVLO; power 12V rail first"));
    return false;
  }
  if (vinOvervoltage()) {
    Serial.println(F("#ERR VIN >= OVP; check 12V rail"));
    return false;
  }
  if (!board_.as5600Ok() && !board_.as5600Alive()) {
    Serial.println(F("#ERR ID_FLUX requires AS5600 on I2C"));
    return false;
  }
  if (!ensureCurrentSenseAligned()) return false;

  Serial.println(F("#ID_FLUX Spinning wheel no-load at 3.0 & 6.0 motor rps (AS5600 ref)..."));
  const float r_eff = motor_.phase_resistance + sl_cfg::kExtraResistanceOhms;
  const float target_rps[2] = {sl_cfg::kIdLowMotorRps, sl_cfg::kIdHighMotorRps};
  float meas_w[2] = {0.0f, 0.0f};
  float meas_v_bemf[2] = {0.0f, 0.0f};
  float meas_v_dt[2] = {0.0f, 0.0f};

  motor_.controller = MotionControlType::velocity_openloop;
  motor_.voltage_limit = user_voltage_limit_;
  motor_.current_limit = sl_cfg::kIdCurrentA;
  motor_.feed_forward_voltage = {0.0f, 0.0f};
  motor_.feed_forward_current = {0.0f, 0.0f};
  motor_.PID_current_q.limit = user_voltage_limit_;
  motor_.PID_current_d.limit = user_voltage_limit_;
  setSharedEnableForBenchOp(true);
  motor_.enable();

  float cur_rad_s = 0.0f;
  for (int pt = 0; pt < 2; ++pt) {
    const float goal_rad_s = target_rps[pt] * _2PI;
    const uint32_t settle_start = millis();
    uint32_t prev_ms = settle_start;
    uint32_t settle_ticks = 0;
    while (static_cast<uint32_t>(millis() - settle_start) < sl_cfg::kIdSettleMs) {
      const uint32_t now_ms = millis();
      if (!board_.backgroundTaskRunning()) {
        board_.updateWheelEncoder(now_ms);
        board_.updateVin();
      }
      const float dt_s = sl_ctrl::clampValue(static_cast<float>(now_ms - prev_ms) * 1e-3f, 0.0f, 0.05f);
      prev_ms = now_ms;
      const float step = sl_cfg::kStartupAccelRadS2 * dt_s;
      if (cur_rad_s + step < goal_rad_s) {
        cur_rad_s += step;
      } else {
        cur_rad_s = goal_rad_s;
      }
      cs_.setCachingEnabled(true);
      cs_.invalidateCache();
      motor_.loopFOC();
      motor_.move(cur_rad_s);
      cs_.setCachingEnabled(false);

      const PhaseCurrent_s raw = cs_.lastPhaseCurrents();
      const float peak = sl_ctrl::computePeakPhaseCurrent(raw.a, raw.b);
      if (!checkOverCurrent(now_ms, peak) || !checkVinRun(now_ms)) {
        motor_.disable();
        setSharedEnableForBenchOp(false);
        return false;
      }
      if ((++settle_ticks & 0x3Fu) == 0u) yield();
    }

    const uint32_t sample_start = millis();
    double sum_w = 0.0;
    double sum_v_bemf = 0.0;
    double sum_v_dt = 0.0;
    uint32_t count = 0;
    while (static_cast<uint32_t>(millis() - sample_start) < sl_cfg::kIdSampleMs) {
      const uint32_t now_ms = millis();
      if (!board_.backgroundTaskRunning()) {
        board_.updateWheelEncoder(now_ms);
        board_.updateVin();
      }
      cs_.setCachingEnabled(true);
      cs_.invalidateCache();
      motor_.loopFOC();
      motor_.move(goal_rad_s);
      cs_.setCachingEnabled(false);

      const PhaseCurrent_s raw = cs_.lastPhaseCurrents();
      const float peak = sl_ctrl::computePeakPhaseCurrent(raw.a, raw.b);
      if (!checkOverCurrent(now_ms, peak) || !checkVinRun(now_ms)) {
        motor_.disable();
        setSharedEnableForBenchOp(false);
        return false;
      }

      const float vin_scale = sl_ctrl::clampValue(board_.vinVolts() / sl_cfg::kSupplyVolts,
                                                  sl_cfg::kVinScaleMin, sl_cfg::kVinScaleMax);
      const float w_mech = fabsf(board_.wheelVelocityRadS()) * sl_cfg::kGearRatio;
      const float w_elec = w_mech * static_cast<float>(motor_.pole_pairs);
      // In forced +q no-load I/f, rotor d-axis aligns with +q so BEMF lies on -d while dead-time
      // drop lies on +q. Separate the orthogonal axes instead of using hypot().
      const float vq_real = motor_.voltage.q * vin_scale;
      const float vd_real = motor_.voltage.d * vin_scale;
      // In forced +q I/f the rotor d-axis aligns with +q, so the stator d-axis voltage is
      // v_d = R*i_d - w_e*Ld*i_q - w_e*psi (field frame rotated 90 deg from rotor dq), not Lq.
      const float ld = (std::isfinite(motor_.axis_inductance.d) && motor_.axis_inductance.d > 0.0f)
                           ? motor_.axis_inductance.d
                           : sl_cfg::kDefaultLdH;
      const float v_bemf = fabsf(vd_real - r_eff * motor_.current.d + w_elec * ld * motor_.current.q);
      const float v_dt_nom = (vq_real - r_eff * motor_.current.q) / vin_scale;
      if (std::isfinite(v_bemf) && std::isfinite(v_dt_nom) && std::isfinite(w_mech)) {
        sum_v_bemf += static_cast<double>(v_bemf);
        sum_v_dt += static_cast<double>(v_dt_nom);
        sum_w += static_cast<double>(w_mech);
        ++count;
      }
      if ((count & 0x3Fu) == 0u) yield();
    }
    if (count < 20u) {
      motor_.disable();
      setSharedEnableForBenchOp(false);
      Serial.println(F("#ERR ID_FLUX insufficient samples"));
      return false;
    }
    meas_w[pt] = static_cast<float>(sum_w / static_cast<double>(count));
    meas_v_bemf[pt] = static_cast<float>(sum_v_bemf / static_cast<double>(count));
    meas_v_dt[pt] = static_cast<float>(sum_v_dt / static_cast<double>(count));
  }

  motor_.disable();
  setSharedEnableForBenchOp(false);
  clearRuntimeOutputs();

  const sl_ctrl::FluxDeadTimeIdResult res = sl_ctrl::computeFluxAndDeadTimeFromTwoPoint(
      meas_w[0], meas_v_bemf[0], meas_v_dt[0], meas_w[1], meas_v_bemf[1], meas_v_dt[1],
      motor_.pole_pairs);
  if (!res.valid) {
    Serial.print(F("#ERR ID_FLUX invalid regression w1="));
    Serial.print(meas_w[0], 2);
    Serial.print(F(" vd1="));
    Serial.print(meas_v_bemf[0], 3);
    Serial.print(F(" vq1="));
    Serial.print(meas_v_dt[0], 3);
    Serial.print(F(" w2="));
    Serial.print(meas_w[1], 2);
    Serial.print(F(" vd2="));
    Serial.print(meas_v_bemf[1], 3);
    Serial.print(F(" vq2="));
    Serial.println(meas_v_dt[1], 3);
    return false;
  }

  motor_.KV_rating = res.kv_rating;
  v_deadtime_v_ = res.v_deadtime_v;
#if USE_SENSORLESS_OBSERVER
  observer_.setDeadTimeVolts(res.v_deadtime_v);
#endif
  recomputeObserverFluxLinkage();

  Serial.print(F("#ID_FLUX OK psi="));
  Serial.print(res.flux_linkage_wb * 1000.0f, 3);
  Serial.print(F("mWb KV="));
  Serial.print(res.kv_rating, 1);
  Serial.print(F(" Vdt="));
  Serial.print(res.v_deadtime_v, 3);
  Serial.println(F("V (send Q to save to NVS)"));
  return true;
}

bool SlDrive::saveCalibrationToNvs() {
  sl_store::ChannelCalibration cal;
  cal.pole_pairs = motor_.pole_pairs;
  cal.r_ph_ohms = motor_.phase_resistance;
  cal.ld_h = (std::isfinite(motor_.axis_inductance.d) && motor_.axis_inductance.d > 0.0f)
                 ? motor_.axis_inductance.d
                 : sl_cfg::kDefaultLdH;
  cal.lq_h = (std::isfinite(motor_.axis_inductance.q) && motor_.axis_inductance.q > 0.0f)
                 ? motor_.axis_inductance.q
                 : motor_.phase_inductance;
  cal.kv_rating = motor_.KV_rating;
  cal.v_deadtime_v = currentDeadTimeVolts();
#if USE_SENSORLESS_OBSERVER
  cal.ortega_gain_rad_s = observer_.ortegaGain();
#else
  cal.ortega_gain_rad_s = sl_cfg::kOrtegaGainRadS;
#endif
  cal.current_limit_a = user_current_limit_;
  cal.voltage_limit_v = user_voltage_limit_;
  cal.openloop_current_a = openloop_current_;
  cal.max_bus_current_a = max_bus_current_a_;
  cal.invert_wheel = board_.invertWheelEncoder();

  const bool ok = sl_store::saveChannelCalibration(channel_id_, cal);
  Serial.print(ok ? F("#NVS_SAVED ch=") : F("#ERR NVS_SAVE_FAILED ch="));
  Serial.println(pins_.name);
  return ok;
}

bool SlDrive::clearCalibrationNvs() {
  const bool ok = sl_store::clearChannelCalibration(channel_id_);
  Serial.print(ok ? F("#NVS_CLEARED ch=") : F("#ERR NVS_CLEAR_FAILED ch="));
  Serial.println(pins_.name);
  return ok;
}

void SlDrive::printStatus() {
  Serial.print(F("#BOOT foc_sensorless v"));
  Serial.print(sl_cfg::kFirmwareVersion);
  Serial.print(F(" ch="));
  Serial.print(pins_.name);
  Serial.print(F(" mode="));
  Serial.print(USE_SENSORLESS_OBSERVER ? F("HYBRID_OBS") : F("B_OPENLOOP"));
  Serial.print(F(" vin="));
  Serial.print(board_.vinVolts(), 2);
  Serial.print(F("V loopFOC="));
  Serial.print(measuredLoopFocHz(), 0);
  Serial.println(F("Hz"));

  Serial.print(F("#PARAMS PP="));
  Serial.print(motor_.pole_pairs);
  Serial.print(F(" R="));
  Serial.print(motor_.phase_resistance, 4);
  Serial.print(F("ohm L="));
  Serial.print(motor_.phase_inductance * 1000.0f, 4);
  Serial.print(F("mH KV="));
  Serial.print(motor_.KV_rating, 1);
  Serial.print(F(" Ilim="));
  Serial.print(user_current_limit_, 2);
  Serial.print(F("A Vlim="));
  Serial.print(user_voltage_limit_, 2);
  Serial.print(F("V OLi="));
  Serial.print(openloop_current_, 2);
  Serial.print(F("A Ibus="));
  Serial.print(max_bus_current_a_, 2);
  Serial.println(F("A"));
}

void SlDrive::printEncoderStatus() {
  const As5600Status st = board_.readMagnetStatus();
  Serial.print(F("#AS5600 i2c="));
  Serial.print(st.i2c_ok ? 1 : 0);
  Serial.print(F(" MD="));
  Serial.print(st.detected ? 1 : 0);
  Serial.print(F(" ML="));
  Serial.print(st.too_weak ? 1 : 0);
  Serial.print(F(" MH="));
  Serial.print(st.too_strong ? 1 : 0);
  Serial.print(F(" raw="));
  Serial.print(board_.rawCounts());
  Serial.print(F(" wheel_rad="));
  Serial.print(board_.wheelAngleRad(), 3);
  Serial.print(F(" wheel_rps="));
  Serial.print(board_.wheelVelocityRadS() / _2PI, 3);
  const sl_ctrl::As5600Stats stats = board_.as5600Stats();
  Serial.print(F(" nack="));
  Serial.print(stats.i2c_failures);
  Serial.print(F(" corrupt="));
  Serial.print(stats.corrupt_reads);
  Serial.print(F(" mismatch="));
  Serial.print(stats.mismatch_ticks);
  Serial.print(F(" jump="));
  Serial.print(stats.jump_rejects);
  Serial.print(F(" resid="));
  Serial.print(stats.residual_rejects);
  Serial.print(F(" rec="));
  Serial.println(stats.recoveries);
}

void SlDrive::setTelemetryEnabled(bool en) {
  telemetry_enabled_ = en;
  Serial.println(en ? F("#TELEM ON (20 Hz AS5600 odom + FOC)") : F("#TELEM OFF"));
}

void SlDrive::resetOdometry() {
  board_.resetOdometry();
  Serial.println(F("#ODOM_RESET wheel_rad=0.000"));
}

void SlDrive::printTelemetryIfDue(uint32_t now_ms) {
  // Stream AS5600 wheel odometry continuously even while IDLE/disabled (paused only by 'T').
  if (!telemetry_enabled_) return;
  if (static_cast<uint32_t>(now_ms - last_telem_ms_) < sl_cfg::kTelemetryPeriodMs) return;
  if (Serial.availableForWrite() < 112) return;  // Never block loopFOC() on UART TX
  last_telem_ms_ = now_ms;

  // CSV: t_s,state,cmd_m_rps,obs_m_rps,wheel_rad,wheel_rps,iq,id,vq,ipeak,trim,phase_deg,ibus_a,ilim_a
  Serial.print(static_cast<float>(now_ms) * 1e-3f, 2);
  Serial.print(',');
  Serial.print(sl_ctrl::driveStateName(last_out_.state));
  Serial.print(',');
  Serial.print(cmd_motor_rad_s_ / _2PI, 2);
  Serial.print(',');
  Serial.print(last_obs_vel_ / _2PI, 2);
  Serial.print(',');
  Serial.print(board_.wheelAngleRad(), 3);
  Serial.print(',');
  Serial.print(board_.wheelVelocityRadS() / _2PI, 3);
  Serial.print(',');
  Serial.print(motor_.current.q, 2);
  Serial.print(',');
  Serial.print(motor_.current.d, 2);
  Serial.print(',');
  Serial.print(motor_.voltage.q, 2);
  Serial.print(',');
  Serial.print(last_peak_a_, 2);
  Serial.print(',');
  Serial.print(last_out_.closed_loop ? dual_vel_ctrl_.integrator()
                                     : (last_out_.outer_trim_rad_s / _2PI),
               2);
  Serial.print(',');
  Serial.print(last_phase_err_rad_ * (180.0f / _PI), 1);
  Serial.print(',');
  Serial.print(last_bus_current_est_, 2);
  Serial.print(',');
  Serial.print(active_current_limit_, 2);
  Serial.print(',');
#if USE_SENSORLESS_OBSERVER
  Serial.print(observer_.core().fluxNormWb() * 1000.0f, 3);
  Serial.print(',');
  Serial.println(observer_.core().disturbanceDVolts(), 3);
#else
  Serial.println(F("0.000,0.000"));
#endif
}

uint8_t SlDrive::thermalPercent() const {
  const float e_trip = thermal_guard_.config().e_trip_a2s > 0.0f
                           ? thermal_guard_.config().e_trip_a2s
                           : 1.0f;
  const float pct = 100.0f * thermal_guard_.energy() / e_trip;
  return static_cast<uint8_t>(std::min(100.0f, std::max(0.0f, pct)));
}

void SlDrive::fillBinaryTelemetry(sl_proto::DualStateFeedback* fb, int channel_index) const {
  if (fb == nullptr) return;
  sl_proto::DualStateM0& m = (channel_index == 0) ? fb->m0 : fb->m1;
  m.wheel_mrad = static_cast<int32_t>(lroundf(board_.wheelAngleRad() * 1000.0f));
  const float wheel_rad_s = board_.wheelVelocityRadS();
  m.vel_rps_x100 = static_cast<int16_t>(
      lroundf(wheel_rad_s / _2PI * sl_cfg::kGearRatio * 100.0f));
  m.iq_ma = static_cast<int16_t>(lroundf(motor_.current.q * 1000.0f));
  m.id_ma = static_cast<int16_t>(lroundf(motor_.current.d * 1000.0f));
  uint8_t flags = 0;
  if (faulted()) flags |= 0x01;
  if (enabled()) flags |= 0x02;
  if (last_out_.closed_loop) flags |= 0x04;
  if (last_out_.resync_triggered || resync_telem_pending_) flags |= 0x08;
  if (sl_ctrl::driveStateName(last_out_.state) != nullptr &&
      last_out_.state == sl_ctrl::DriveState::OPENLOOP_RAMP) {
    flags |= 0x10;
  }
  m.st_flags = flags;
  if (channel_index == 0) {
    fb->vin_mv = sl_proto::scaledToMilliSaturated(board_.vinVolts());
    fb->ibus_ma = sl_proto::ampsToMilliampsSaturated(last_bus_current_est_);
    fb->thermal_pct = thermalPercent();
    fb->fault_code = fault_code_;
  } else {
    fb->ibus_ma = sl_proto::addChannelCurrentMilliamps(fb->ibus_ma, last_bus_current_est_);
    if (faulted() && fb->fault_code == sl_proto::kFaultNone) {
      fb->fault_code = fault_code_;
    }
  }
}

void SlDrive::fillDebugTelemetry(sl_proto::DebugStateFeedback* fb, int channel_index) const {
  if (fb == nullptr) return;
  sl_proto::DebugChannel& d = fb->ch[(channel_index == 0) ? 0 : 1];
  d.vel_cmd_rps_x100 =
      sl_proto::roundToI16Saturated(last_out_.motor_target_rad_s / _2PI * 100.0f);
  d.vel_obs_rps_x100 = sl_proto::roundToI16Saturated(last_obs_vel_ / _2PI * 100.0f);
  d.vq_mv = sl_proto::roundToI16Saturated(motor_.voltage.q * 1000.0f);
  d.vd_mv = sl_proto::roundToI16Saturated(motor_.voltage.d * 1000.0f);
  d.iq_cmd_ma = sl_proto::roundToI16Saturated(last_iq_cmd_ * 1000.0f);
  d.id_cmd_ma = sl_proto::roundToI16Saturated(last_id_cmd_ * 1000.0f);
  d.iq_ma = sl_proto::roundToI16Saturated(motor_.current.q * 1000.0f);
  d.id_ma = sl_proto::roundToI16Saturated(motor_.current.d * 1000.0f);
  d.ilim_ma = sl_proto::roundToU16Saturated(active_current_limit_ * 1000.0f);
  d.peak_ma = sl_proto::roundToU16Saturated(last_peak_a_ * 1000.0f);
  d.integrator_ma = sl_proto::roundToI16Saturated(dual_vel_ctrl_.integrator() * 1000.0f);
  d.outer_trim_rps_x100 =
      sl_proto::roundToI16Saturated(last_out_.outer_trim_rad_s / _2PI * 100.0f);
  d.phase_err_cdeg = sl_proto::roundToI16Saturated(last_phase_err_rad_ * 18000.0f / _PI);
  d.as5600_raw = board_.rawCounts();
  d.flux_permille = 0;
  d.theta_flux_cdeg = 0;
  d.disturb_d_mv = 0;
  uint8_t flags = 0;
  if (board_.as5600Ok()) flags |= 0x01;
  if (phase_valid_) flags |= 0x04;
  if (last_out_.closed_loop) flags |= 0x08;
  if (mtpa_enabled_) flags |= 0x10;
  if (last_out_.observer_lock_slow) flags |= 0x20;
  if (last_out_.soft_fallback_triggered) flags |= 0x40;
  if (last_out_.desync_fallback_triggered) flags |= 0x80;
#if USE_SENSORLESS_OBSERVER
  if (observer_.core().fluxValid()) flags |= 0x02;
  d.disturb_d_mv =
      sl_proto::roundToI16Saturated(observer_.core().disturbanceDVolts() * 1000.0f);
  if (phase_valid_) {
    d.flux_permille = sl_proto::roundToU16Saturated(observer_.core().fluxRatio() * 1000.0f);
    float theta = observer_.core().rawFluxAngleRad();
    if (std::isfinite(theta)) {
      theta = fmodf(theta, _2PI);
      if (theta < 0.0f) theta += _2PI;
    }
    d.theta_flux_cdeg = sl_proto::roundToU16Saturated(theta * 18000.0f / _PI);
  }
#endif
  d.flags = flags;
  d.state = static_cast<uint8_t>(last_out_.state);
  d.resync_count = last_out_.resync_count;
  d.fault_reason = static_cast<uint8_t>(last_out_.fault);

  const sl_ctrl::As5600Stats stats = board_.as5600Stats();
  const uint32_t counts[6] = {stats.i2c_failures, stats.corrupt_reads, stats.mismatch_ticks,
                              stats.jump_rejects, stats.residual_rejects, stats.recoveries};
  if (channel_index == 0) {
    fb->loop_foc_hz_x10 = sl_proto::roundToU16Saturated(measuredLoopFocHz() * 10.0f);
    fb->fault_code = fault_code_;
    for (int i = 0; i < 6; ++i) {
      fb->as5600_stats[i] =
          static_cast<uint16_t>(counts[i] > 65535u ? 65535u : counts[i]);
    }
  } else {
    for (int i = 0; i < 6; ++i) {
      const uint32_t total = static_cast<uint32_t>(fb->as5600_stats[i]) + counts[i];
      fb->as5600_stats[i] = static_cast<uint16_t>(total > 65535u ? 65535u : total);
    }
    if (faulted() && fb->fault_code == sl_proto::kFaultNone) {
      fb->fault_code = fault_code_;
    }
  }
}

void SlDrive::printBridgeTelemetryIfDue(uint32_t now_ms) {
  if (!telemetry_enabled_) return;
  if (static_cast<uint32_t>(now_ms - last_telem_ms_) < sl_cfg::kTelemetryPeriodMs) return;
  if (Serial.availableForWrite() < 64) return;  // Never block loopFOC() on UART TX
  last_telem_ms_ = now_ms;

  // Bridge CSV (foc_bridge_core::ParseFocLine): t_s,ch,mech_rad,vel_rps,iq_a,mode
  // vel_rps reports AS5600-measured motor-equivalent rps (wheel_rps * gear_ratio) when available.
  const float motor_equiv_rps =
      board_.as5600Ok() ? (board_.wheelVelocityRadS() * sl_cfg::kGearRatio / _2PI)
                        : (last_out_.motor_target_rad_s / _2PI);
  const bool report_resync = resync_telem_pending_ || last_out_.resync_triggered;
  resync_telem_pending_ = false;
  const char* mode_str =
      report_resync ? "RESYNC" : sl_ctrl::driveStateName(last_out_.state);

  Serial.print(static_cast<float>(now_ms) * 1e-3f, 3);
  Serial.print(',');
  Serial.print(channel_id_);
  Serial.print(',');
  Serial.print(board_.wheelAngleRad(), 3);
  Serial.print(',');
  Serial.print(motor_equiv_rps, 3);
  Serial.print(',');
  Serial.print(motor_.current.q, 2);
  Serial.print(',');
  Serial.println(mode_str);
}
