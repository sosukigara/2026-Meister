#ifdef ARDUINO

#include "hal/servo_output.h"

#include "hal/ledc_pwm.h"
#include "servo_adjust_math.h"

namespace servo_adjust {

bool ServoOutput::Begin(uint8_t pin, uint32_t freq_hz, uint8_t resolution_bits) {
  pin_ = pin;
  freq_hz_ = freq_hz;
  resolution_bits_ = resolution_bits;
  attached_ = hal::ledc::Attach(pin_, freq_hz_, resolution_bits_);
  return attached_;
}

bool ServoOutput::WritePulseUs(uint16_t pulse_us) {
  if (!attached_) {
    return false;
  }
  hal::ledc::WriteDuty(pin_, PulseUsToDuty(pulse_us, freq_hz_, resolution_bits_));
  return true;
}

void ServoOutput::Off() {
  if (attached_) {
    hal::ledc::WriteDuty(pin_, 0);
  }
}

}  // namespace servo_adjust

#endif  // ARDUINO
