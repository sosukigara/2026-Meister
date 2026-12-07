#ifdef ARDUINO

#include "hal/pwm_servo.h"

#include <Arduino.h>

#include "hal/ledc_pwm.h"

namespace meister {
namespace hal {

PwmServoChannel::PwmServoChannel(int8_t pin, int16_t rangeMinTenths,
                                 int16_t rangeMaxTenths, uint16_t minUs,
                                 uint16_t maxUs, uint32_t freqHz,
                                 uint8_t resolutionBits)
    : pin_(pin),
      rangeMinTenths_(rangeMinTenths),
      rangeMaxTenths_(rangeMaxTenths),
      minUs_(minUs),
      maxUs_(maxUs),
      freqHz_(freqHz),
      resolutionBits_(resolutionBits) {}

bool PwmServoChannel::begin() {
  if (rangeMaxTenths_ <= rangeMinTenths_ || maxUs_ < minUs_ ||
      freqHz_ == 0 || resolutionBits_ == 0 || resolutionBits_ > 20) {
    attached_ = false;
    return false;
  }
  if (pin_ < 0) {
    attached_ = false;
    return true;
  }
  attached_ = ledc::attach(static_cast<uint8_t>(pin_), freqHz_, resolutionBits_);
  if (attached_) {
    neutral();
  }
  return attached_;
}

bool PwmServoChannel::setAngleTenths(int16_t tenths) {
  if (pin_ < 0) {
    return true;
  }
  if (!attached_ || rangeMaxTenths_ <= rangeMinTenths_ || maxUs_ < minUs_) {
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
  const uint64_t scale = (1ULL << resolutionBits_) * static_cast<uint64_t>(freqHz_);
  const uint64_t num =
      (static_cast<uint64_t>(minUs_) * span +
       delta * static_cast<uint64_t>(maxUs_ - minUs_)) *
      scale;
  const uint64_t den = span * 1000000ULL;
  const uint32_t duty = static_cast<uint32_t>((num + den / 2ULL) / den);
  ledc::write(static_cast<uint8_t>(pin_), duty);
  return true;
}

void PwmServoChannel::neutral() {
  const int16_t mid = static_cast<int16_t>(
      rangeMinTenths_ +
      (static_cast<int32_t>(rangeMaxTenths_) - rangeMinTenths_) / 2);
  setAngleTenths(mid);
}

}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
