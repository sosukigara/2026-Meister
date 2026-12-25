#pragma once

#include <stdint.h>

namespace servo_adjust {

enum class ButtonEvent : uint8_t { kNone, kShortPress, kLongPress };

// Debounced push-button state machine. Active polarity and GPIO reads stay outside.
class PushButtonLogic {
 public:
  PushButtonLogic(uint32_t debounce_ms, uint32_t long_press_ms);

  // Call every loop with the raw "pressed" level and millis().
  ButtonEvent Update(bool raw_pressed, uint32_t now_ms);

 private:
  uint32_t debounce_ms_;
  uint32_t long_press_ms_;
  bool initialized_ = false;
  bool stable_pressed_ = false;
  bool candidate_pressed_ = false;
  uint32_t candidate_since_ms_ = 0;
  uint32_t pressed_at_ms_ = 0;
  bool long_fired_ = false;
};

}  // namespace servo_adjust
