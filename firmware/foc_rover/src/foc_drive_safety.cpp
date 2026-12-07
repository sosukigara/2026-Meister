#include "foc_drive.h"

#include "foc_config.h"

void FocDrive::stop() {
  // Only start the 10 s open-loop cooldown if open loop was actually enabled,
  // so calling stop() after diagnose()/probeCurrents() doesn't overwrite their 2 s cooldown.
  const bool was_openloop = motor_.enabled && openLoopActive();
  motor_.disable();
  resetVelocityPid();
  if (was_openloop) openloop_cool_until_ = millis() + foc_cfg::kOpenLoopCooldownMs;
  target_ = 0.0f;
  current_over_ = false;
  current_hard_ = false;
  cs_suspect_ = false;
  desync_suspect_ = false;
  vin_low_ = false;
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
  const float ia = c.a >= 0.0f ? c.a : -c.a;
  const float ib = c.b >= 0.0f ? c.b : -c.b;
  const float icv = c.a + c.b;  // ic is not wired; recover from ia+ib+ic=0
  const float ic = icv >= 0.0f ? icv : -icv;
  const float m = ia > ib ? ia : ib;
  return ic > m ? ic : m;
}

void FocDrive::updateDynamicVoltageLimit() {
  const float vlim = foc::safeVoltageLimit(shaftVelocityRps());
  motor_.voltage_limit = vlim;
  motor_.PID_current_q.limit = vlim;
  motor_.PID_current_d.limit = foc_cfg::kPidCurrentDLimitV;
}

bool FocDrive::checkOverCurrent(uint32_t now, float trip_amps, uint32_t trip_ms) {
  // Hard sub-6 A fast backstop (5.6 A / 5 ms) debounces single-sample switching spikes
  // while cutting gates before MOSFET thermal burnout.
  if (phase_current_max_ >= foc_cfg::kHardOcTripAmps) {
    if (!current_hard_) {
      current_hard_ = true;
      current_hard_since_ms_ = now;
    } else if (foc::timeoutElapsed(now, current_hard_since_ms_, foc_cfg::kHardOcTripMs)) {
      const float seen = phase_current_max_;
      emergencyStop();
      printPrefix();
      Serial.print(F("OC_HARD sub-6A trip, I="));
      Serial.print(seen, 2);
      Serial.println(F(" A"));
      return false;
    }
  } else {
    current_hard_ = false;
  }
  if (phase_current_max_ > trip_amps) {
    if (!current_over_) {
      current_over_ = true;
      current_over_since_ms_ = now;
    } else if (foc::timeoutElapsed(now, current_over_since_ms_, trip_ms)) {
      const float seen = phase_current_max_;
      emergencyStop();
      printPrefix();
      Serial.print(F("OC overcurrent trip, I="));
      Serial.print(seen, 2);
      Serial.println(F(" A"));
      return false;
    }
  } else {
    current_over_ = false;
  }
  return true;
}

bool FocDrive::checkCurrentSenseFeedback(uint32_t now) {
  if (!foc_cfg::kCurrentSenseCheckEnabled || !ready_) return true;
  const float speed = fabsf(motor_.shaft_velocity);
  const float vq = fabsf(motor_.voltage.q);
  const float iq = fabsf(motor_.current.q);
  const float expected = vq / foc_cfg::kPhaseResistanceOhms;
  const bool low_speed_suspect =
      speed < foc_cfg::kCsCheckMaxSpeedRad &&
      vq >= foc_cfg::kCsCheckMinVoltageVolts &&
      iq < expected * foc_cfg::kCsCheckMinRatio;
  const bool saturated_suspect = vq > foc_cfg::kCsLossVoltageVolts &&
                                 iq < foc_cfg::kCsLossCurrentAmps;
  if (!low_speed_suspect && !saturated_suspect) {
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
  if (id > foc_cfg::kDesyncIdAmps) {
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

bool FocDrive::checkHealth(uint32_t now) {
  if (!motor_.enabled) return true;
  if (!foc::timeoutElapsed(now, last_health_ms_, foc_cfg::kHealthPeriodMs)) return true;
  last_health_ms_ = now;

  const float vin = board_.vinVolts();
  if (vin < foc_cfg::kRuntimeUndervoltageVolts) {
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
    if (!board_.as5600Alive()) {
      if (++sensor_fail_count_ >= 3) {
        ready_ = false;
        emergencyStop();
        printPrefix();
        Serial.println(F("SENSOR_LOST AS5600 NACK, recalibrate with C"));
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
  if (motor_.enabled && !checkHealth(now)) return;

  if (openLoopActive()) {
    if (motor_.enabled &&
        foc::timeoutElapsed(now, openloop_t0ms_, foc_cfg::kOpenLoopTimeoutMs)) {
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
  if (motor_.enabled) updateDynamicVoltageLimit();
  motor_.loopFOC();
  if (motor_.enabled) {
    phase_current_max_ = readPhaseCurrentMax();
    if (!checkOverCurrent(now, foc_cfg::kClosedLoopOcTripAmps,
                          foc_cfg::kClosedLoopOcTripMs)) {
      return;
    }
    if (!checkCurrentSenseFeedback(now)) return;
    if (!checkDesync(now)) return;
    motor_.move(target_);
  }
}
