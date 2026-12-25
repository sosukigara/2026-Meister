#include "push_button_logic.h"

namespace servo_adjust {

PushButtonLogic::PushButtonLogic(uint32_t debounce_ms, uint32_t long_press_ms)
    : debounce_ms_(debounce_ms), long_press_ms_(long_press_ms) {}

ButtonEvent PushButtonLogic::Update(bool raw_pressed, uint32_t now_ms) {
  if (!initialized_ || raw_pressed != candidate_pressed_) {
    candidate_pressed_ = raw_pressed;
    candidate_since_ms_ = now_ms;
    initialized_ = true;
  }

  ButtonEvent event = ButtonEvent::kNone;
  if (candidate_pressed_ != stable_pressed_ &&
      static_cast<uint32_t>(now_ms - candidate_since_ms_) >= debounce_ms_) {
    stable_pressed_ = candidate_pressed_;
    if (stable_pressed_) {
      pressed_at_ms_ = now_ms;
      long_fired_ = false;
    } else if (!long_fired_) {
      // Short press is reported on release so a long press never also fires a short press.
      event = ButtonEvent::kShortPress;
    }
  }

  if (event == ButtonEvent::kNone && stable_pressed_ && !long_fired_ &&
      static_cast<uint32_t>(now_ms - pressed_at_ms_) >= long_press_ms_) {
    long_fired_ = true;
    event = ButtonEvent::kLongPress;
  }
  return event;
}

}  // namespace servo_adjust
