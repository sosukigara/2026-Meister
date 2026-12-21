#include "foc_drive.h"

#include "foc_config.h"

bool FocDrive::motionAllowed() {
  if (fault_) {
    printPrefix();
    Serial.println(F("ERR fault latched, S to clear"));
    return false;
  }
  if (!motor_inited_) {
    printPrefix();
    Serial.println(F("ERR motor not initialized"));
    return false;
  }
  // Enforce 10 V start gate and OVP gate when starting from stopped; runtime sag is handled by checkHealth().
  if (!motor_.enabled && board_.undervoltage()) {
    printPrefix();
    Serial.print(F("ERR undervoltage, motion refused. vin="));
    Serial.print(board_.vinVolts(), 2);
    Serial.println(F(" V"));
    return false;
  }
  if (board_.overvoltage()) {
    printPrefix();
    Serial.print(F("ERR overvoltage, motion refused. vin="));
    Serial.print(board_.vinVolts(), 2);
    Serial.println(F(" V"));
    return false;
  }
  return true;
}

bool FocDrive::prepareClosedLoop(MotionControlType type) {
  if (!ready_ || !sensor_ok_) return false;
  const bool starting = !motor_.enabled || motor_.controller != type;
  if (!starting) return true;
  if (motor_.enabled && openLoopActive()) {
    printPrefix();
    Serial.println(F("ERR stop open loop first"));
    return false;
  }
  // Probe AS5600 + magnet presence before enabling so a lost sensor or slipped magnet is caught immediately.
  const auto mag = board_.readAs5600MagnetStatus();
  if (!mag.i2c_ok || !mag.detected) {
    ready_ = false;
    printPrefix();
    Serial.println(!mag.i2c_ok ? F("ERR AS5600 not responding, recalibrate with C")
                               : F("ERR AS5600 magnet not detected, check magnet & recalibrate with C"));
    if (motor_.enabled) emergencyStop();
    return false;
  }
  motor_.controller = type;
  motor_.current_limit = user_current_limit_;
  motor_.PID_velocity.limit = user_current_limit_;
  updateDynamicVoltageLimit();
  // Reset integrator only on mode entry; resetting on deadman resends pulses PWM.
  if (type == MotionControlType::velocity || type == MotionControlType::angle) {
    resetVelocityPid();
  }
  if (!motor_.enabled) motor_.enable();
  return true;
}

bool FocDrive::commandTorque(float torque) {
  if (!motionAllowed()) return false;
  if (!ready_) return false;
  if (!prepareClosedLoop(MotionControlType::torque)) return false;
  last_motion_cmd_ms_ = millis();
  target_ = applyInvert(foc::clampSpeedRps(torque, user_current_limit_));
  return true;
}

bool FocDrive::commandVelocity(float vel_rps) {
  if (!motionAllowed()) return false;
  if (!ready_) return false;
  if (!prepareClosedLoop(MotionControlType::velocity)) return false;
  last_motion_cmd_ms_ = millis();
  target_ = applyInvert(foc::clampSpeedRps(vel_rps, foc::kClosedLoopMaxRps)) * _2PI;
  return true;
}

bool FocDrive::commandAngle(float rad) {
  if (!motionAllowed()) return false;
  if (!ready_) return false;
  if (!prepareClosedLoop(MotionControlType::angle)) return false;
  last_motion_cmd_ms_ = millis();
  target_ = applyInvert(foc::clampAngleRad(rad));
  return true;
}

bool FocDrive::startOpenLoop(float target_rad_s) {
  if (motor_.enabled && !openLoopActive()) {
    printPrefix();
    Serial.println(F("ERR stop the closed loop first"));
    return false;
  }
  if (foc::cooldownActive(openloop_cool_active_, millis(), openloop_cool_since_ms_,
                          openloop_cool_duration_ms_)) {
    printPrefix();
    Serial.println(F("BUSY cooling, wait"));
    return false;
  }
  if (!pole_pairs_confirmed_) {
    printPrefix();
    Serial.println(F("WARN pole pairs unconfirmed; speed will be wrong until P is set"));
  }
  motor_.controller = MotionControlType::velocity_openloop;
  motor_.current_limit = user_current_limit_;
  motor_.voltage_limit = openloop_voltage_;
  target_ = target_rad_s;
  const uint32_t now = millis();
  openloop_t0ms_ = now;
  last_motion_cmd_ms_ = now;
  motor_.enable();
  return true;
}

bool FocDrive::commandOpenLoopVelocity(float vel_rps) {
  if (!motionAllowed()) return false;
  const float target =
      applyInvert(foc::clampSpeedRps(vel_rps, foc::kOpenLoopMaxRps)) * _2PI;
  if (openLoopActive() && motor_.enabled) {
    if (motor_.controller != MotionControlType::velocity_openloop) {
      printPrefix();
      Serial.println(F("ERR stop the current open loop first"));
      return false;
    }
    target_ = target;  // retarget without resetting the 10 s timeout
    last_motion_cmd_ms_ = millis();
    return true;
  }
  return startOpenLoop(target);
}

bool FocDrive::diagnose() {
  if (!motionAllowed()) return false;
  if (motor_.enabled) {
    printPrefix();
    Serial.println(F("ERR diagnosis needs a stopped channel"));
    return false;
  }
  if (foc::cooldownActive(openloop_cool_active_, millis(), openloop_cool_since_ms_,
                          openloop_cool_duration_ms_)) {
    printPrefix();
    Serial.println(F("BUSY cooling, wait"));
    return false;
  }

  motor_.controller = MotionControlType::velocity_openloop;
  motor_.current_limit = user_current_limit_;
  motor_.voltage_limit = openloop_voltage_;
  motor_.enable();
  motor_.motion_cnt = motor_.motion_downsample;
  motor_.move(0.0f);
  delay(10);
  float ia = 0.0f, ib = 0.0f;
  constexpr int kSamples = 100;
  for (int i = 0; i < kSamples; ++i) {
    const PhaseCurrent_s c = cs_.getPhaseCurrents();
    const float peak = foc::clarkePhaseCurrentAmps(c.a, c.b);
    // Blocking loop bypasses poll(), so check OC and bus voltage per sample.
    if (!std::isfinite(peak) || peak >= foc_cfg::kOpenLoopOcTripAmps || peak >= foc_cfg::kHardOcTripAmps) {
      emergencyStop();
      printPrefix();
      Serial.print(F("DIAG OC aborted, I="));
      Serial.print(peak, 2);
      Serial.println(F(" A"));
      return false;
    }
    if (board_.overvoltage() || board_.undervoltage()) {
      emergencyStop();
      printPrefix();
      Serial.print(F("DIAG VIN fault aborted, Vin="));
      Serial.print(board_.vinVolts(), 2);
      Serial.println(F(" V"));
      return false;
    }
    ia += c.a;
    ib += c.b;
    delay(2);
  }
  motor_.disable();
  ia /= kSamples;
  ib /= kSamples;
  const float ma = fabsf(ia);
  const float mb = fabsf(ib);
  const float mc = fabsf(ia + ib);
  float measured = ma > mb ? ma : mb;
  if (mc > measured) measured = mc;
  const float expected = openloop_voltage_ / foc_cfg::kPhaseResistanceOhms;
  const float ratio = expected > 0.0f ? measured / expected : 0.0f;
  openloop_cool_active_ = true;
  openloop_cool_since_ms_ = millis();
  openloop_cool_duration_ms_ = foc_cfg::kDiagnoseCooldownMs;

  printPrefix();
  Serial.print(F("DIAG ia_a="));
  Serial.print(ia, 3);
  Serial.print(F(" ib_a="));
  Serial.print(ib, 3);
  Serial.print(F(" expected_a="));
  Serial.print(expected, 2);
  Serial.print(F(" ratio="));
  Serial.print(ratio, 2);
  if (ratio < 0.20f || ratio > 5.0f) {
    Serial.println(F(" CS_SUSPECT (check R010 marking / gain / wiring)"));
  } else {
    Serial.println(F(" CS_OK"));
  }
  return true;
}

bool FocDrive::probeCurrents() {
  if (!motionAllowed()) return false;
  if (motor_.enabled) {
    printPrefix();
    Serial.println(F("ERR probe needs a stopped channel"));
    return false;
  }
  if (foc::cooldownActive(openloop_cool_active_, millis(), openloop_cool_since_ms_,
                          openloop_cool_duration_ms_)) {
    printPrefix();
    Serial.println(F("BUSY cooling, wait"));
    return false;
  }

  // Mirrors driverAlign() single-phase excitation; driven phase should read ~2x return phase.
  motor_.enable();
  delay(50);
  const PhaseCurrent_s z = cs_.getPhaseCurrents();
  printPrefix();
  Serial.print(F("CUR_OFF "));
  Serial.print(z.a, 3);
  Serial.print(' ');
  Serial.println(z.b, 3);

  for (int ph = 0; ph < 3; ++ph) {
    driver_.setPwm(ph == 0 ? foc_cfg::kAlignVoltageVolts : 0.0f,
                   ph == 1 ? foc_cfg::kAlignVoltageVolts : 0.0f,
                   ph == 2 ? foc_cfg::kAlignVoltageVolts : 0.0f);
    for (int w = 0; w < 100; ++w) {
      const PhaseCurrent_s cw = cs_.getPhaseCurrents();
      const float peak = foc::clarkePhaseCurrentAmps(cw.a, cw.b);
      if (!std::isfinite(peak) || peak >= foc_cfg::kOpenLoopOcTripAmps || peak >= foc_cfg::kHardOcTripAmps) {
        driver_.setPwm(0, 0, 0);
        emergencyStop();
        printPrefix();
        Serial.print(F("PROBE OC aborted, I="));
        Serial.print(peak, 2);
        Serial.println(F(" A"));
        return false;
      }
      delay(2);
    }
    PhaseCurrent_s c = cs_.getPhaseCurrents();
    const float init_peak = foc::clarkePhaseCurrentAmps(c.a, c.b);
    if (!std::isfinite(init_peak) || init_peak >= foc_cfg::kOpenLoopOcTripAmps ||
        init_peak >= foc_cfg::kHardOcTripAmps) {
      driver_.setPwm(0, 0, 0);
      emergencyStop();
      printPrefix();
      Serial.print(F("PROBE OC aborted, I="));
      Serial.print(init_peak, 2);
      Serial.println(F(" A"));
      return false;
    }
    for (int i = 0; i < 100; ++i) {
      const PhaseCurrent_s c1 = cs_.getPhaseCurrents();
      const float peak = foc::clarkePhaseCurrentAmps(c1.a, c1.b);
      if (!std::isfinite(peak) || peak >= foc_cfg::kOpenLoopOcTripAmps || peak >= foc_cfg::kHardOcTripAmps) {
        driver_.setPwm(0, 0, 0);
        emergencyStop();
        printPrefix();
        Serial.print(F("PROBE OC aborted, I="));
        Serial.print(peak, 2);
        Serial.println(F(" A"));
        return false;
      }
      c.a = c.a * 0.6f + 0.4f * c1.a;
      c.b = c.b * 0.6f + 0.4f * c1.b;
      delay(3);
    }
    driver_.setPwm(0, 0, 0);
    delay(100);
    printPrefix();
    Serial.print(F("CUR_DRIVE_"));
    Serial.print(ph == 0 ? 'A' : (ph == 1 ? 'B' : 'C'));
    Serial.print(F(" ia "));
    Serial.print(c.a, 3);
    Serial.print(F(" ib "));
    Serial.print(c.b, 3);
    Serial.print(F(" ratio "));
    Serial.println(fabsf(c.b) > 1e-4f ? fabsf(c.a / c.b) : 0.0f, 3);
  }
  motor_.disable();
  openloop_cool_active_ = true;
  openloop_cool_since_ms_ = millis();
  openloop_cool_duration_ms_ = foc_cfg::kDiagnoseCooldownMs;
  return true;
}

void FocDrive::resetVelocityPid() {
  const float ramp = motor_.PID_velocity.output_ramp;
  const float limit = motor_.PID_velocity.limit;
  motor_.PID_velocity = PIDController(foc_cfg::kPidVelP, foc_cfg::kPidVelI, foc_cfg::kPidVelD,
                                      ramp, limit);
}
