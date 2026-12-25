#pragma once

#include <stdint.h>

#include "push_button_logic.h"

namespace servo_adjust {

class PushButton {
 public:
  PushButton(int8_t pin, uint32_t debounce_ms, uint32_t long_press_ms);

  void Begin();
  ButtonEvent Poll(uint32_t now_ms);

 private:
  int8_t pin_;
  PushButtonLogic logic_;
};

}  // namespace servo_adjust
