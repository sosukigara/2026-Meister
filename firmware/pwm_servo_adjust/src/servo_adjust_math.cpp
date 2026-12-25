#include "servo_adjust_math.h"

namespace servo_adjust {

uint16_t ClampPulseUs(int32_t pulse_us, uint16_t min_us, uint16_t max_us) {
  if (pulse_us < static_cast<int32_t>(min_us)) {
    return min_us;
  }
  if (pulse_us > static_cast<int32_t>(max_us)) {
    return max_us;
  }
  return static_cast<uint16_t>(pulse_us);
}

uint32_t PulseUsToDuty(uint16_t pulse_us, uint32_t freq_hz, uint8_t resolution_bits) {
  if (resolution_bits == 0 || resolution_bits > 20) {
    return 0;
  }
  const uint64_t ticks = static_cast<uint64_t>(pulse_us) * static_cast<uint64_t>(freq_hz) *
                         (1ULL << resolution_bits);
  const uint64_t rounded = (ticks + 500000ULL) / 1000000ULL;
  const uint64_t max_duty = (1ULL << resolution_bits) - 1ULL;
  return rounded > max_duty ? static_cast<uint32_t>(max_duty) : static_cast<uint32_t>(rounded);
}

int32_t EstimateAngleTenths(uint16_t pulse_us, uint16_t min_us, uint16_t max_us) {
  if (max_us <= min_us) {
    return 0;
  }
  const int32_t clamped = ClampPulseUs(pulse_us, min_us, max_us);
  const int32_t span = static_cast<int32_t>(max_us) - static_cast<int32_t>(min_us);
  const int64_t numerator = static_cast<int64_t>(clamped - static_cast<int32_t>(min_us)) * 1800;
  return static_cast<int32_t>((numerator + span / 2) / span);
}

int32_t AngleTenthsToPulseUs(int32_t angle_tenths, uint16_t min_us, uint16_t max_us) {
  if (angle_tenths < 0) {
    angle_tenths = 0;
  }
  if (angle_tenths > 1800) {
    angle_tenths = 1800;
  }
  if (max_us <= min_us) {
    return min_us;
  }
  const int32_t span = static_cast<int32_t>(max_us) - static_cast<int32_t>(min_us);
  const int64_t numerator = static_cast<int64_t>(angle_tenths) * span;
  return static_cast<int32_t>(min_us) + static_cast<int32_t>((numerator + 900) / 1800);
}

}  // namespace servo_adjust
