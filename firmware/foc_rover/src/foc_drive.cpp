#include "foc_drive.h"

#include "foc_config.h"

FocDrive::FocDrive(FocBoard& board, const foc_cfg::MotorPins& pins, const char* name,
                   bool invert, Print& monitor)
    : board_(board),
      pins_(pins),
      name_(name),
      invert_(invert),
      monitor_(monitor),
      driver_(pins.pwm_a, pins.pwm_b, pins.pwm_c, pins.enable),
      cs_(foc_cfg::kShuntOhms, foc_cfg::kCurrentSenseGain, pins.cs_a, pins.cs_b),
      sensor_(AS5600_I2C),
      motor_(foc_cfg::kConfirmedPolePairs > 0 ? foc_cfg::kConfirmedPolePairs
                                              : foc_cfg::kDefaultPolePairs) {
  pole_pairs_confirmed_ = foc_cfg::kConfirmedPolePairs > 0;
}

void FocDrive::printPrefix() {
  Serial.print('#');
  Serial.print(name_);
  Serial.print(' ');
}

bool FocDrive::beginDrivers() {
  driver_.voltage_power_supply = foc_cfg::kSupplyVolts;
  driver_.voltage_limit = foc_cfg::kDriverVoltageLimitVolts;
  driver_.init();
  driver_.disable();
  motor_.linkDriver(&driver_);

  cs_.init();
  motor_.linkCurrentSense(&cs_);

  // Set fast mode before first sensor read; NACK gates closed loop.
  sensor_ok_ = board_.setAs5600FastMode();
  if (!sensor_ok_) {
    printPrefix();
    Serial.println(F("ERR AS5600 CONF write failed"));
  } else {
    const As5600MagnetStatus mag = board_.readAs5600MagnetStatus();
    printPrefix();
    if (!mag.i2c_ok) {
      Serial.println(F("WARN AS5600 STATUS read failed"));
    } else if (!mag.detected) {
      Serial.println(F("WARN AS5600 magnet NOT detected (check diametral magnet / gap)"));
    } else if (mag.too_weak) {
      Serial.println(F("WARN AS5600 magnet too weak (reduce gap to ~1 mm)"));
    } else if (mag.too_strong) {
      Serial.println(F("WARN AS5600 magnet too strong (increase gap to ~1-2 mm)"));
    } else {
      Serial.println(F("MAGNET OK (MD=1, ML=0, MH=0)"));
    }
  }
  sensor_.init(&board_.i2c());
  if (sensor_ok_) motor_.linkSensor(&sensor_);

  motor_.torque_controller = TorqueControlType::foc_current;
  motor_.controller = MotionControlType::torque;
  // SpaceVectorPWM yields ~15.5% higher voltage headroom on 12 V; centered PWM matches INA240A2.
  motor_.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor_.modulation_centered = 1;
  motor_.motion_downsample = foc_cfg::kMotionDownsample;

  motor_.current_limit = user_current_limit_;
  motor_.velocity_limit = foc_cfg::kVelocityLimitRadS;
  motor_.voltage_limit = foc::kSafeVoltageBaseV;
  motor_.voltage_sensor_align = foc_cfg::kAlignVoltageVolts;
  motor_.monitor_port = &monitor_;

  applyGains();

  printPrefix();
  Serial.print(F("SHUNT "));
  Serial.print(foc_cfg::kShuntOhms, 3);
  Serial.println(F(" ohm (verify R010; 1 mohm makes every reading 10x low)"));

  printPrefix();
  Serial.print(F("POLE_PAIRS "));
  Serial.print(motor_.pole_pairs);
  Serial.println(pole_pairs_confirmed_
                     ? F(" (confirmed)")
                     : F(" UNCONFIRMED - set P before closed loop (magnets / 2)"));

  printPrefix();
  Serial.print(F("OPEN_LOOP "));
  Serial.print(openloop_voltage_, 2);
  Serial.println(F(" V"));

  printPrefix();
  Serial.print(F("ALIGN "));
  Serial.print(motor_.voltage_sensor_align, 2);
  Serial.println(F(" V"));

  return sensor_ok_;
}

bool FocDrive::beginMotor() {
  // Always initialize motor_ so powering 12 V after opening USB serial does not require reboot.
  motor_.init();
  motor_.disable();
  motor_inited_ = true;

  // Re-apply current loop limits after motor_.init() because SimpleFOC resets them to voltage_limit.
  motor_.PID_current_q.limit = foc::kSafeVoltageBaseV;
  motor_.PID_current_d.limit = foc_cfg::kPidCurrentDLimitV;

  if (board_.undervoltage()) {
    printPrefix();
    Serial.print(F("NOTE undervoltage at boot (vin="));
    Serial.print(board_.vinVolts(), 2);
    Serial.println(F(" V), motion gated until >=10 V"));
    return false;
  }

  if (!sensor_ok_) {
    printPrefix();
    Serial.println(F("NOTE no sensor, closed loop gated. O open loop only."));
    return false;
  }

  if (!foc_cfg::kAutoAlignOnBoot) {
    printPrefix();
    Serial.println(F("NOTE boot alignment off, run C to align"));
    return false;
  }

  if (!pole_pairs_confirmed_) {
    printPrefix();
    Serial.println(F("ERR pole pairs unconfirmed, alignment refused. Set P first."));
    return false;
  }

  motor_.enable();
  const bool aligned = motor_.initFOC() != 0;
  motor_.disable();
  ready_ = aligned && pole_pairs_confirmed_;
  reportZeroElec(aligned ? "ZERO_ELEC" : "ALIGN_FAIL");
  if (!ready_) {
    printPrefix();
    Serial.println(F("ERR alignment failed, closed loop gated"));
  }
  return ready_;
}

void FocDrive::applyGains() {
  motor_.PID_current_q.P = foc_cfg::kPidCurrentP;
  motor_.PID_current_q.I = foc_cfg::kPidCurrentI;
  motor_.PID_current_q.output_ramp = foc_cfg::kPidCurrentRampVps;
  motor_.PID_current_q.limit = foc::kSafeVoltageBaseV;
  motor_.PID_current_d.P = foc_cfg::kPidCurrentP;
  motor_.PID_current_d.I = foc_cfg::kPidCurrentI;
  motor_.PID_current_d.output_ramp = foc_cfg::kPidCurrentRampVps;
  motor_.PID_current_d.limit = foc_cfg::kPidCurrentDLimitV;
  motor_.LPF_current_q.Tf = foc_cfg::kLpfCurrentTf;
  motor_.LPF_current_d.Tf = foc_cfg::kLpfCurrentTf;
  motor_.PID_velocity.P = foc_cfg::kPidVelP;
  motor_.PID_velocity.I = foc_cfg::kPidVelI;
  motor_.PID_velocity.D = foc_cfg::kPidVelD;
  motor_.PID_velocity.output_ramp = foc_cfg::kPidVelRamp;
  motor_.PID_velocity.limit = user_current_limit_;
  motor_.LPF_velocity.Tf = foc_cfg::kLpfVelTf;
  motor_.P_angle.P = foc_cfg::kPidAngleP;
}
