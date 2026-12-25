#pragma once

#include <stdint.h>

namespace servo_adjust {

class ServoOutput {
 public:
  bool Begin(uint8_t pin, uint32_t freq_hz, uint8_t resolution_bits);
  bool WritePulseUs(uint16_t pulse_us);
  void Off();

 private:
  uint8_t pin_ = 0;
  uint32_t freq_hz_ = 0;
  uint8_t resolution_bits_ = 0;
  bool attached_ = false;
};

}  // namespace servo_adjust
