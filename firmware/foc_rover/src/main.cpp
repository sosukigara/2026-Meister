#include <Arduino.h>

#include "foc_board.h"
#include "foc_config.h"
#include "foc_console.h"
#include "foc_drive.h"
#include "foc_prefixed_print.h"

namespace {

PrefixedPrint sfPrint(Serial, "#SF ");

FocBoard board0(foc_cfg::kM0Pins.i2c_bus, foc_cfg::kM0Pins.i2c_sda, foc_cfg::kM0Pins.i2c_scl);
FocBoard board1(foc_cfg::kM1Pins.i2c_bus, foc_cfg::kM1Pins.i2c_sda, foc_cfg::kM1Pins.i2c_scl);
FocDrive drive0(board0, foc_cfg::kM0Pins, "M0", foc_cfg::kInvertM0, sfPrint);
FocDrive drive1(board1, foc_cfg::kM1Pins, "M1", foc_cfg::kInvertM1, sfPrint);
FocConsole console(drive0, drive1, board0);

}  // namespace

void setup() {
  pinMode(foc_cfg::kSharedEnablePin, OUTPUT);
  digitalWrite(foc_cfg::kSharedEnablePin, LOW);
  Serial.begin(foc_cfg::kSerialBaud);

  board0.begin();
  board1.begin();
  // Configure both drivers before either motor_.init() raises the shared ENABLE pin.
  drive0.beginDrivers();
  drive1.beginDrivers();
  drive0.beginMotor();
  drive1.beginMotor();
  console.begin();
}

void loop() { console.poll(); }
