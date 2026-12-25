#ifdef ARDUINO

#include "hal/push_button.h"

#include <Arduino.h>

namespace servo_adjust {

PushButton::PushButton(int8_t pin, uint32_t debounce_ms, uint32_t long_press_ms)
    : pin_(pin), logic_(debounce_ms, long_press_ms) {}

void PushButton::Begin() { pinMode(static_cast<uint8_t>(pin_), INPUT_PULLUP); }

ButtonEvent PushButton::Poll(uint32_t now_ms) {
  // Active LOW: internal pull-up holds HIGH, pressing connects the pin to GND.
  const bool pressed = digitalRead(static_cast<uint8_t>(pin_)) == LOW;
  return logic_.Update(pressed, now_ms);
}

}  // namespace servo_adjust

#endif  // ARDUINO
