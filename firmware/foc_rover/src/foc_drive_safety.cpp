#include "foc_drive.h"

#include "foc_config.h"

void FocDrive::stop() {
  // Only start the 10 s open-loop cooldown if open loop was actually enabled,
  // so calling stop() after diagnose()/probeCurrents() doesn't overwrite their 2 s cooldown.
  const bool was_openloop = motor_.enabled && openLoopActive();
  motor_.disable();
  motor_.controller = MotionControlType::torque;
  resetVelocityPid();
  motor_.PID_current_q = PIDController(foc_cfg::kPidCurrentP, foc_cfg::kPidCurrentI, 0.0f,
                                       foc_cfg::kPidCurrentRampVps, foc::kSafeVoltageBaseV);
  motor_.PID_current_d = PIDController(foc_cfg::kPidCurrentP, foc_cfg::kPidCurrentI, 0.0f,
                                       foc_cfg::kPidCurrentRampVps, foc_cfg::kPidCurrentDLimitV);
  motor_.LPF_current_q = LowPassFilter(foc_cfg::kLpfCurrentTf);
  motor_.LPF_current_d = LowPassFilter(foc_cfg::kLpfCurrentTf);
  motor_.current_sp = 0.0f;
  motor_.voltage = {0.0f, 0.0f};
  motor_.current = {0.0f, 0.0f};
  motor_.motion_cnt = motor_.motion_downsample;
  if (was_openloop) {
    openloop_cool_active_ = true;
    openloop_cool_since_ms_ = millis();
    openloop_cool_duration_ms_ = foc_cfg::kOpenLoopCooldownMs;
  }
  target_ = 0.0f;
  current_over_db_.reset();
  current_hard_db_.reset();
  cs_suspect_ = false;
  desync_suspect_ = false;
  vin_low_ = false;
  vin_high_ = false;
  phase_current_max_ = 0.0f;
  motor_.voltage_limit = foc::kSafeVoltageBaseV;
  motor_.PID_current_q.limit = foc::kSafeVoltageBaseV;
  motor_.PID_current_d.limit = foc_cfg::kPidCurrentDLimitV;
}

void FocDrive::emergencyStop() {
  stop();
  fault_ = true;
}

void FocDrive::clearFault() {
  fault_ = false;
  sensor_fail_count_ = 0;
}

float FocDrive::readPhaseCurrentMax() {
  const PhaseCurrent_s c = cs_.getPhaseCurrents();
  return foc::clarkePhaseCurrentAmps(c.a, c.b);
}

void FocDrive::updateDynamicVoltageLimit() {
  const float vlim = foc::safeVoltageLimit(shaftVelocityRps());
  motor_.voltage_limit = vlim;
  motor_.PID_current_q.limit = vlim;
  motor_.PID_current_d.limit = foc_cfg::kPidCurrentDLimitV;
}

bool FocDrive::checkOverCurrent(uint32_t now, float trip_amps, uint32_t trip_ms) {
  // Hard fast backstop (3.15 A / 5 ms, below +/-3.30 A INA240A2 clip) debounces
  // single-sample switching spikes while cutting gates before ADC saturation.
  const bool hard_active =
      !std::isfinite(phase_current_max_) || phase_current_max_ >= foc_cfg::kHardOcTripAmps;
  if (current_hard_db_.update(now, hard_active, foc_cfg::kHardOcTripMs)) {
    const float seen = phase_current_max_;
    emergencyStop();
    printPrefix();
    Serial.print(F("OC_HARD sub-6A trip, I="));
    Serial.print(seen, 2);
    Serial.println(F(" A"));
    return false;
  }
  const bool over_active = !std::isfinite(phase_current_max_) || phase_current_max_ > trip_amps;
  if (current_over_db_.update(now, over_active, trip_ms)) {
    const float seen = phase_current_max_;
    emergencyStop();
    printPrefix();
    Serial.print(F("OC overcurrent trip, I="));
    Serial.print(seen, 2);
    Serial.println(F(" A"));
    return false;
  }
  return true;
}

bool FocDrive::checkCurrentSenseFeedback(uint32_t now) {
  if (!foc_cfg::kCurrentSenseCheckEnabled || !ready_) return true;
  const float speed = fabsf(motor_.shaft_velocity);
  const float vel_rps = speed / _2PI;
  const float vq = fabsf(motor_.voltage.q);
  const float iq = fabsf(motor_.current.q);
  const bool non_finite_suspect =
      !std::isfinite(speed) || !std::isfinite(vq) || !std::isfinite(iq);
  const float back_emf = vel_rps * foc_cfg::kBackEmfVPerRps;
  const float vq_resistive = vq > back_emf ? (vq - back_emf) : 0.0f;
  float expected = vq_resistive / foc_cfg::kPhaseResistanceOhms;
  if (expected > user_current_limit_) expected = user_current_limit_;
  const bool low_speed_suspect =
      speed < foc_cfg::kCsCheckMaxSpeedRad &&
      vq >= foc_cfg::kCsCheckMinVoltageVolts &&
      iq < expected * foc_cfg::kCsCheckMinRatio;
  const bool saturated_suspect = vq_resistive > foc_cfg::kCsLossResistiveVolts &&
                                 iq < foc_cfg::kCsLossCurrentAmps;
  if (!non_finite_suspect && !low_speed_suspect && !saturated_suspect) {
    cs_suspect_ = false;
    return true;
  }
  if (!cs_suspect_) {
    cs_suspect_ = true;
    cs_suspect_since_ms_ = now;
    return true;
  }
  if (foc::timeoutElapsed(now, cs_suspect_since_ms_, foc_cfg::kCsCheckMs)) {
    emergencyStop();
    printPrefix();
    Serial.print(F("CS_LOSS measured I="));
    Serial.print(iq, 2);
    Serial.print(F(" A vs expected "));
    Serial.print(expected, 2);
    Serial.println(F(" A (shunt/gain/wiring?)"));
    return false;
  }
  return true;
}

bool FocDrive::checkDesync(uint32_t now) {
  if (!ready_) return true;
  const float id = fabsf(motor_.current.d);
  if (!std::isfinite(id) || id > foc_cfg::kDesyncIdAmps) {
    if (!desync_suspect_) {
      desync_suspect_ = true;
      desync_since_ms_ = now;
    } else if (foc::timeoutElapsed(now, desync_since_ms_, foc_cfg::kDesyncMs)) {
      emergencyStop();
      printPrefix();
      Serial.print(F("DESYNC excessive |Id|="));
      Serial.print(id, 2);
      Serial.println(F(" A (check magnet/PP/alignment)"));
      return false;
    }
  } else {
    desync_suspect_ = false;
  }
  return true;
}

bool FocDrive::checkOvervoltage(uint32_t now) {
  if (!motor_.enabled) return true;
  if (static_cast<uint32_t>(now - last_ovp_ms_) < 2u) return true;
  last_ovp_ms_ = now;
  const float vin = board_.vinVolts();
  if (!std::isfinite(vin) || vin > foc_cfg::kOvervoltageVolts) {
    if (!vin_high_) {
      vin_high_ = true;
      vin_high_since_ms_ = now;
    } else if (foc::timeoutElapsed(now, vin_high_since_ms_, foc_cfg::kOvervoltageMs)) {
      emergencyStop();
      printPrefix();
      Serial.print(F("VIN_HIGH stopped, vin="));
      Serial.print(vin, 2);
      Serial.println(F(" V"));
      return false;
    }
  } else {
    vin_high_ = false;
  }
  return true;
}

bool FocDrive::checkHealth(uint32_t now) {
  if (!motor_.enabled) return true;
  if (!foc::timeoutElapsed(now, last_health_ms_, foc_cfg::kHealthPeriodMs)) return true;
  last_health_ms_ = now;

  const float vin = board_.vinVolts();
  if (!std::isfinite(vin) || vin < foc_cfg::kRuntimeUndervoltageVolts) {
    if (!vin_low_) {
      vin_low_ = true;
      vin_low_since_ms_ = now;
    } else if (foc::timeoutElapsed(now, vin_low_since_ms_,
                                   foc_cfg::kRuntimeUndervoltageMs)) {
      emergencyStop();
      printPrefix();
      Serial.print(F("VIN_LOW stopped, vin="));
      Serial.print(vin, 2);
      Serial.println(F(" V"));
      return false;
    }
  } else {
    vin_low_ = false;
  }

  if (ready_ && sensor_ok_) {
    const As5600MagnetStatus st = board_.readAs5600MagnetStatus();
    if (!st.i2c_ok || !st.detected) {
      if (++sensor_fail_count_ >= 3) {
        ready_ = false;
        emergencyStop();
        printPrefix();
        Serial.println(st.i2c_ok ? F("SENSOR_LOST AS5600 magnet missing (MD=0)")
                                 : F("SENSOR_LOST AS5600 NACK, recalibrate with C"));
        return false;
      }
    } else {
      sensor_fail_count_ = 0;
    }
  }
  return true;
}

void FocDrive::poll() {
  if (fault_) {
    if (motor_.enabled) motor_.disable();
    return;
  }

  const uint32_t now = millis();
  if (motor_.enabled && !checkOvervoltage(now)) return;
  if (motor_.enabled && !checkHealth(now)) return;

  if (openLoopActive()) {
    if (motor_.enabled &&
        (foc::timeoutElapsed(now, openloop_t0ms_, foc_cfg::kOpenLoopTimeoutMs) ||
         foc::timeoutElapsed(now, last_motion_cmd_ms_, foc_cfg::kCommandTimeoutMs))) {
      stop();
      printPrefix();
      Serial.println(F("TIMEOUT open loop stopped"));
      return;
    }
    if (motor_.enabled) {
      phase_current_max_ = readPhaseCurrentMax();
      if (!checkOverCurrent(now, foc_cfg::kOpenLoopOcTripAmps,
                            foc_cfg::kOpenLoopOcTripMs)) {
        return;
      }
      motor_.move(target_);
      if (sensor_ok_ &&
          foc::timeoutElapsed(now, last_idle_sensor_ms_, foc_cfg::kSensorPollIdleMs)) {
        last_idle_sensor_ms_ = now;
        sensor_.update();
      }
    }
    return;
  }

  if (motor_.enabled &&
      foc::timeoutElapsed(now, last_motion_cmd_ms_, foc_cfg::kCommandTimeoutMs)) {
    stop();
    printPrefix();
    Serial.println(F("CMD_TIMEOUT stopped"));
    return;
  }
  if (motor_.enabled) {
    updateDynamicVoltageLimit();
    motor_.loopFOC();
    phase_current_max_ = readPhaseCurrentMax();
    if (!checkOverCurrent(now, foc_cfg::kClosedLoopOcTripAmps,
                          foc_cfg::kClosedLoopOcTripMs)) {
      return;
    }
    if (!checkCurrentSenseFeedback(now)) return;
    if (!checkDesync(now)) return;
    motor_.move(target_);
  } else if (ready_ && sensor_ok_ &&
             foc::timeoutElapsed(now, last_idle_sensor_ms_, foc_cfg::kSensorPollIdleMs)) {
    last_idle_sensor_ms_ = now;
    sensor_.update();
  }
}
