#include "foc_drive.h"

#include "foc_config.h"

void FocDrive::reportZeroElec(const char* tag) {
  printPrefix();
  Serial.print(tag);
  Serial.print(' ');
  Serial.print(motor_.zero_electric_angle, 4);
  Serial.println(F(" rad (LA8308 reference value unknown; verify PP and direction)"));
}

bool FocDrive::checkMagnetBeforeAlign() {
  const As5600MagnetStatus mag = board_.readAs5600MagnetStatus();
  if (!mag.i2c_ok) {
    printPrefix();
    Serial.println(F("ERR AS5600 STATUS read failed, alignment refused"));
    return false;
  }
  if (!mag.detected) {
    printPrefix();
    Serial.println(F("ERR AS5600 magnet NOT detected (MD=0), alignment refused"));
    return false;
  }
  if (mag.too_weak) {
    printPrefix();
    Serial.println(F("WARN AS5600 magnet too weak (ML=1); reduce gap to prevent desync"));
  }
  if (mag.too_strong) {
    printPrefix();
    Serial.println(F("WARN AS5600 magnet too strong (MH=1); increase gap to prevent desync"));
  }
  return true;
}

bool FocDrive::alignNow(float volts, const char* ok_tag) {
  if (!board_.setAs5600FastMode()) {
    printPrefix();
    Serial.println(F("ERR AS5600 CONF write failed, alignment refused"));
    return false;
  }
  if (!sensor_ok_) {
    sensor_ok_ = true;
    sensor_.init(&board_.i2c());
    motor_.linkSensor(&sensor_);
  }
  if (!checkMagnetBeforeAlign()) return false;
  // Clear both fields so initFOC() does not skip alignment.
  motor_.voltage_sensor_align = volts;
  motor_.zero_electric_angle = NOT_SET;
  motor_.sensor_direction = static_cast<int>(NOT_SET);
  motor_.enable();
  const bool ok = motor_.initFOC() != 0;
  motor_.disable();
  sensor_fail_count_ = 0;
  ready_ = ok && pole_pairs_confirmed_;
  reportZeroElec(ok ? ok_tag : "ALIGN_FAIL");
  if (!ok) {
    printPrefix();
    Serial.println(F("ERR alignment failed, closed loop gated"));
  }
  return ready_;
}

bool FocDrive::calibrate() {
  if (!motionAllowed()) return false;
  if (!pole_pairs_confirmed_) {
    printPrefix();
    Serial.println(F("ERR set P <pairs> before C (LA8308 value unconfirmed)"));
    return false;
  }
  if (motor_.enabled) {
    printPrefix();
    Serial.println(F("ERR calibrate needs a stopped channel"));
    return false;
  }
  return alignNow(foc_cfg::kAlignVoltageVolts, "CAL_OK");
}

bool FocDrive::setAlignVoltage(float volts) {
  if (!foc::validAlignVoltage(volts)) {
    printPrefix();
    Serial.print(F("ERR Z "));
    Serial.print(foc::kAlignVoltageMin, 2);
    Serial.print(F("-"));
    Serial.print(foc::kAlignVoltageMax, 2);
    Serial.println(F(" V"));
    return false;
  }
  if (!motionAllowed()) return false;
  if (!pole_pairs_confirmed_) {
    printPrefix();
    Serial.println(F("ERR set P <pairs> before Z"));
    return false;
  }
  if (motor_.enabled) {
    printPrefix();
    Serial.println(F("ERR alignment needs a stopped channel"));
    return false;
  }
  const bool ok = alignNow(volts, "ALIGN_OK");
  printPrefix();
  Serial.print(F("ALIGN_V "));
  Serial.print(volts, 2);
  Serial.println(ok ? F(" V ok") : F(" V FAILED"));
  return ok;
}
