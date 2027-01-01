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
  // Leave PWM duty off until an explicit angle command arrives to avoid full-speed whip on boot/brownout.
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
  const double pulseUs = static_cast<double>(minUs_) +
                         (static_cast<double>(delta) *
                          static_cast<double>(maxUs_ - minUs_)) /
                             static_cast<double>(span);
  const double maxTicks = static_cast<double>(1ULL << resolutionBits_);
  const double rawDuty = (pulseUs * static_cast<double>(freqHz_) * maxTicks) / 1000000.0;
  const uint32_t maxDuty = static_cast<uint32_t>((1ULL << resolutionBits_) - 1ULL);
  uint32_t targetDuty = 0;
  if (rawDuty >= static_cast<double>(maxDuty)) {
    targetDuty = maxDuty;
  } else if (rawDuty > 0.0) {
    targetDuty = static_cast<uint32_t>(rawDuty + 0.5);
    if (targetDuty > maxDuty) {
      targetDuty = maxDuty;
    }
  }
  static constexpr uint32_t kRampMs = 300;
  const uint32_t now_us = micros();
  const uint32_t minPulseDuty = static_cast<uint32_t>(
      (static_cast<uint64_t>(minUs_) * freqHz_ * (1ULL << resolutionBits_)) / 1000000ULL);
  const uint32_t maxPulseDuty = static_cast<uint32_t>(
      (static_cast<uint64_t>(maxUs_) * freqHz_ * (1ULL << resolutionBits_)) / 1000000ULL);
  uint32_t maxStep = 0;
  if (!has_duty_) {
    last_duty_ = targetDuty;
  } else {
    const uint32_t dt_us =
        (now_us - last_write_us_ > 1000000u) ? 1000000u : (now_us - last_write_us_);
    maxStep = static_cast<uint32_t>(
        (static_cast<uint64_t>(maxPulseDuty - minPulseDuty) * dt_us) /
        (static_cast<uint64_t>(kRampMs) * 1000ULL));
  }
  uint32_t duty = targetDuty;
  if (targetDuty > last_duty_ && targetDuty - last_duty_ > maxStep) {
    duty = last_duty_ + maxStep;
  } else if (last_duty_ > targetDuty && last_duty_ - targetDuty > maxStep) {
    duty = last_duty_ - maxStep;
  }
  ledc::write(static_cast<uint8_t>(pin_), duty);
  last_duty_ = duty;
  last_write_us_ = now_us;
  has_duty_ = true;
  return true;
}

void PwmServoChannel::neutral() {
  const int16_t mid = static_cast<int16_t>(
      rangeMinTenths_ +
      (static_cast<int32_t>(rangeMaxTenths_) - rangeMinTenths_) / 2);
  setAngleTenths(mid);
}

void PwmServoChannel::disable() {
  if (pin_ >= 0 && attached_) {
    ledc::write(static_cast<uint8_t>(pin_), 0);
  }
  // Forgetting the duty prevents a silent jump when torque is restored.
  has_duty_ = false;
  last_duty_ = 0;
  last_write_us_ = micros();
}

void PwmServoChannel::resume() {
  // PWM servos have no position readback. Never replay a stale duty after E-STOP:
  // the next setAngleTenths() is the explicit command and ramps from 0 to its target.
  has_duty_ = false;
  last_duty_ = 0;
  last_write_us_ = micros();
}

}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
