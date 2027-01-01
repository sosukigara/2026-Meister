#pragma once

#include <stdint.h>

#include "hal/servo.h"

namespace meister {
namespace hal {

inline uint32_t pwmDutyForPulseUs(double pulseUs, uint32_t freqHz, uint8_t resolutionBits) {
  const double maxTicks = static_cast<double>(1ULL << resolutionBits);
  const double rawDuty = (pulseUs * static_cast<double>(freqHz) * maxTicks) / 1000000.0;
  const uint32_t maxDuty = static_cast<uint32_t>((1ULL << resolutionBits) - 1ULL);
  if (rawDuty >= static_cast<double>(maxDuty)) {
    return maxDuty;
  }
  if (rawDuty <= 0.0) {
    return 0;
  }
  const uint32_t duty = static_cast<uint32_t>(rawDuty + 0.5);
  return (duty > maxDuty) ? maxDuty : duty;
}

inline uint32_t pwmPulseDutyTicks(uint16_t pulseUs, uint32_t freqHz, uint8_t resolutionBits) {
  const uint64_t numerator =
      static_cast<uint64_t>(pulseUs) * freqHz * (1ULL << resolutionBits);
  return static_cast<uint32_t>((numerator + 500000ULL) / 1000000ULL);
}

inline uint32_t rampedPwmDuty(uint32_t targetDuty, bool hasDuty, uint32_t lastDuty,
                              uint32_t dtUs, uint32_t minPulseDuty, uint32_t maxPulseDuty,
                              uint32_t rampMs = 300) {
  if (!hasDuty) {
    return targetDuty;
  }
  const uint32_t clampedDtUs = (dtUs > 1000000u) ? 1000000u : dtUs;
  const uint32_t span = (maxPulseDuty > minPulseDuty) ? (maxPulseDuty - minPulseDuty) : 0u;
  const uint32_t maxStep = rampMs == 0
                               ? span
                               : static_cast<uint32_t>(
                                     (static_cast<uint64_t>(span) * clampedDtUs) /
                                     (static_cast<uint64_t>(rampMs) * 1000ULL));
  if (targetDuty > lastDuty && targetDuty - lastDuty > maxStep) {
    return lastDuty + maxStep;
  }
  if (lastDuty > targetDuty && lastDuty - targetDuty > maxStep) {
    return lastDuty - maxStep;
  }
  return targetDuty;
}

class PwmServoChannel : public IServoChannel {
 public:
  // pin < 0 marks an unconnected channel (begin/setAngleTenths succeed as no-op).
  PwmServoChannel(int8_t pin, int16_t rangeMinTenths, int16_t rangeMaxTenths,
                  uint16_t minUs = 1000, uint16_t maxUs = 2000,
                  uint32_t freqHz = 50, uint8_t resolutionBits = 16);

  bool begin() override;
  bool setAngleTenths(int16_t tenths) override;
  void neutral() override;
  void disable();
  void resume();

 private:
  int8_t pin_;
  int16_t rangeMinTenths_;
  int16_t rangeMaxTenths_;
  uint16_t minUs_;
  uint16_t maxUs_;
  uint32_t freqHz_;
  uint8_t resolutionBits_;
  bool attached_ = false;
  bool has_duty_ = false;
  uint32_t last_duty_ = 0;
  uint32_t last_write_us_ = 0;
};

}  // namespace hal
}  // namespace meister
