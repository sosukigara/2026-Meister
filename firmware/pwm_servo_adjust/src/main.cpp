#include <Arduino.h>

#include "adjust_app.h"

namespace {
servo_adjust::AdjustApp gApp;
}

void setup() { gApp.Begin(); }

void loop() { gApp.Poll(); }
