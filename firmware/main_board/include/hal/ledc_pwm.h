#pragma once

#include <stdint.h>

namespace meister {
namespace hal {
namespace ledc {

// Abstracts arduino-esp32 2.x (channel-based) and 3.x (pin-based) LEDC APIs.
bool attach(uint8_t pin, uint32_t freq, uint8_t resolutionBits);

uint16_t attached_count();
uint16_t failed_count();

void write(uint8_t pin, uint32_t duty);

}  // namespace ledc
}  // namespace hal
}  // namespace meister
