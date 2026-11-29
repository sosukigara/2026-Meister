#ifndef FOC_BOARD_H
#define FOC_BOARD_H

#include <Arduino.h>
#include <Wire.h>

class FocBoard {
 public:
  FocBoard(int bus_index, int sda_pin, int scl_pin);

  void begin();

  TwoWire& i2c() { return i2c_; }

  // AS5600 CONF register is volatile; must run on every boot.
  bool setAs5600FastMode();

  bool as5600Alive();

  float vinVolts() const;
  bool undervoltage() const;

 private:
  TwoWire i2c_;
  int sda_pin_;
  int scl_pin_;
};

#endif  // FOC_BOARD_H
