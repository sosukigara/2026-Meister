#ifdef ARDUINO

#include "hal/ledc_pwm.h"

#include <Arduino.h>

namespace servo_adjust {
namespace hal {
namespace ledc {
namespace {

#if ESP_ARDUINO_VERSION_MAJOR < 3
// Single-servo bench firmware owns exactly one LEDC channel on 2.x.
constexpr uint8_t kLedcChannel = 0;
#endif

}  // namespace

bool Attach(uint8_t pin, uint32_t freq_hz, uint8_t resolution_bits) {
  if (freq_hz == 0 || resolution_bits == 0 || resolution_bits > 20) {
    return false;
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ::ledcAttach(pin, freq_hz, resolution_bits);
#else
  if (::ledcSetup(kLedcChannel, freq_hz, resolution_bits) == 0) {
    return false;
  }
  ::ledcAttachPin(pin, kLedcChannel);
  return true;
#endif
}

void WriteDuty(uint8_t pin, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ::ledcWrite(pin, duty);
#else
  (void)pin;
  ::ledcWrite(kLedcChannel, duty);
#endif
}

}  // namespace ledc
}  // namespace hal
}  // namespace servo_adjust

#endif  // ARDUINO
