#ifdef ARDUINO


#include <Arduino.h>
#include "hal/pwm_servo.h"

#include "hal/ledc_pwm.h"

namespace meister {
namespace hal {

PwmServoChannel::PwmServoChannel(uint8_t pin, int16_t rangeMinTenths,
                                 int16_t rangeMaxTenths, uint16_t minUs,
                                 uint16_t maxUs)
    : pin_(pin),
      rangeMinTenths_(rangeMinTenths),
      rangeMaxTenths_(rangeMaxTenths),
      minUs_(minUs),
      maxUs_(maxUs) {}

bool PwmServoChannel::begin() {
  attached_ = ledc::attach(pin_, config::kServoFreqHz, config::kServoResolution);
  if (attached_) {
    neutral();
  }
  return attached_;
}

bool PwmServoChannel::setAngleTenths(int16_t tenths) {
  if (!attached_) {
    return false;
  }
  if (tenths < rangeMinTenths_) {
    tenths = rangeMinTenths_;
  }
  if (tenths > rangeMaxTenths_) {
    tenths = rangeMaxTenths_;
  }
  const uint64_t span = static_cast<uint64_t>(
      static_cast<int32_t>(rangeMaxTenths_) - static_cast<int32_t>(rangeMinTenths_));
  const uint64_t delta = static_cast<uint64_t>(
      static_cast<int32_t>(tenths) - static_cast<int32_t>(rangeMinTenths_));
  const uint64_t scale = (1ULL << config::kServoResolution) * config::kServoFreqHz;
  const uint64_t num =
      (static_cast<uint64_t>(minUs_) * span +
       delta * static_cast<uint64_t>(maxUs_ - minUs_)) *
      scale;
  const uint64_t den = span * 1000000ULL;
  const uint32_t duty = static_cast<uint32_t>((num + den / 2ULL) / den);
  ledc::write(pin_, duty);
  return true;
}

void PwmServoChannel::neutral() {
  const int16_t mid = static_cast<int16_t>(rangeMinTenths_ +
                                           (static_cast<int32_t>(rangeMaxTenths_) - rangeMinTenths_) / 2);
  setAngleTenths(mid);
}

uint32_t PwmServoChannel::PulseUsToDuty(uint32_t us) {
  const uint64_t num =
      static_cast<uint64_t>(us) * (1ULL << config::kServoResolution) * config::kServoFreqHz;
  return static_cast<uint32_t>((num + 500000ULL) / 1000000ULL);
}

}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
