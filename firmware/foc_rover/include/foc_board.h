#ifndef FOC_BOARD_H
#define FOC_BOARD_H

#include <Arduino.h>
#include <Wire.h>

struct As5600MagnetStatus {
  bool i2c_ok = false;
  bool detected = false;    // MD (bit 5)
  bool too_weak = false;    // ML (bit 4)
  bool too_strong = false;  // MH (bit 3)
  uint8_t raw = 0;
};

class FocBoard {
 public:
  FocBoard(int bus_index, int sda_pin, int scl_pin);

  void begin();

  TwoWire& i2c() { return i2c_; }

  // AS5600 CONF register is volatile; must run on every boot.
  bool setAs5600FastMode();

  bool as5600Alive();
  As5600MagnetStatus readAs5600MagnetStatus();

  float vinVolts() const;
  bool undervoltage() const;
  bool overvoltage() const;

 private:
  TwoWire i2c_;
  int sda_pin_;
  int scl_pin_;
};

#endif  // FOC_BOARD_H
