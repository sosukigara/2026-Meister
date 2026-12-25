#pragma once

#include <stdint.h>

namespace servo_adjust {
namespace hal {
namespace ledc {

// Abstracts arduino-esp32 2.x (channel-based) and 3.x (pin-based) LEDC APIs.
bool Attach(uint8_t pin, uint32_t freq_hz, uint8_t resolution_bits);
void WriteDuty(uint8_t pin, uint32_t duty);

}  // namespace ledc
}  // namespace hal
}  // namespace servo_adjust
