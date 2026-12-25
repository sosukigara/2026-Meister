#pragma once

#include <stdint.h>

namespace servo_adjust {

uint16_t ClampPulseUs(int32_t pulse_us, uint16_t min_us, uint16_t max_us);

// LEDC duty scale is 2^resolution_bits over one PWM period.
uint32_t PulseUsToDuty(uint16_t pulse_us, uint32_t freq_hz, uint8_t resolution_bits);

// Nominal angle: min_us -> 0.0 deg, max_us -> 180.0 deg, returned in tenths of a degree.
int32_t EstimateAngleTenths(uint16_t pulse_us, uint16_t min_us, uint16_t max_us);

// Inverse of EstimateAngleTenths. Input is clamped to 0..180.0 deg (0..1800 tenths).
int32_t AngleTenthsToPulseUs(int32_t angle_tenths, uint16_t min_us, uint16_t max_us);

}  // namespace servo_adjust
