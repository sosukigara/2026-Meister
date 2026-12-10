#include "foc_board.h"

#include <cmath>

#include "foc_config.h"

FocBoard::FocBoard(int bus_index, int sda_pin, int scl_pin)
    : i2c_(bus_index), sda_pin_(sda_pin), scl_pin_(scl_pin) {}

void FocBoard::begin() {
  i2c_.begin(sda_pin_, scl_pin_, foc_cfg::kI2cClockHz);
  i2c_.setTimeOut(5);
}

bool FocBoard::setAs5600FastMode() {
  i2c_.beginTransmission(foc_cfg::kAs5600Address);
  i2c_.write(foc_cfg::kAs5600ConfRegister);
  if (i2c_.endTransmission(false) != 0) return false;
  if (i2c_.requestFrom(static_cast<int>(foc_cfg::kAs5600Address), 1) != 1) return false;

  // Read-modify-write: the upper CONF bits hold the zero-rotation / direction settings and
  // must survive this write.
  const uint8_t conf = static_cast<uint8_t>(i2c_.read());
  const uint8_t updated =
      static_cast<uint8_t>((conf & ~foc_cfg::kAs5600ConfFastMask) | foc_cfg::kAs5600ConfFastMask);
  if (updated == conf) return true;

  i2c_.beginTransmission(foc_cfg::kAs5600Address);
  i2c_.write(foc_cfg::kAs5600ConfRegister);
  i2c_.write(updated);
  return i2c_.endTransmission(true) == 0;
}

bool FocBoard::as5600Alive() {
  // Bare ACK ping avoids disturbing the AS5600 angle register pointer.
  i2c_.beginTransmission(foc_cfg::kAs5600Address);
  return i2c_.endTransmission(true) == 0;
}

As5600MagnetStatus FocBoard::readAs5600MagnetStatus() {
  As5600MagnetStatus st;
  i2c_.beginTransmission(foc_cfg::kAs5600Address);
  i2c_.write(foc_cfg::kAs5600StatusRegister);
  if (i2c_.endTransmission(false) != 0) return st;
  if (i2c_.requestFrom(static_cast<int>(foc_cfg::kAs5600Address), 1) != 1) return st;
  st.i2c_ok = true;
  st.raw = static_cast<uint8_t>(i2c_.read());
  st.detected = (st.raw & foc_cfg::kAs5600StatusMdMask) != 0;
  st.too_weak = (st.raw & foc_cfg::kAs5600StatusMlMask) != 0;
  st.too_strong = (st.raw & foc_cfg::kAs5600StatusMhMask) != 0;
  return st;
}

float FocBoard::vinVolts() const {
  return analogReadMilliVolts(foc_cfg::kVinSensePin) * foc_cfg::kVinDividerRatio / 1000.0f;
}

bool FocBoard::undervoltage() const {
  const float v = vinVolts();
  return !std::isfinite(v) || v < foc_cfg::kUndervoltageVolts;
}

bool FocBoard::overvoltage() const {
  const float v = vinVolts();
  return !std::isfinite(v) || v > foc_cfg::kOvervoltageVolts;
}
