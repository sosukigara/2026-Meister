#include <unity.h>

#include <stdint.h>

#include "hal/pwm_servo.h"

using meister::hal::pwmDutyForPulseUs;
using meister::hal::pwmPulseDutyTicks;
using meister::hal::rampedPwmDuty;

namespace {

constexpr uint32_t kFreqHz = 50;
constexpr uint8_t kBits = 16;

uint32_t targetForTenths(int16_t tenths, int16_t minTenths, int16_t maxTenths,
                         uint16_t minUs, uint16_t maxUs) {
  const double span = static_cast<double>(maxTenths - minTenths);
  const double delta = static_cast<double>(tenths - minTenths);
  const double pulseUs = static_cast<double>(minUs) +
                         (delta * static_cast<double>(maxUs - minUs)) / span;
  return pwmDutyForPulseUs(pulseUs, kFreqHz, kBits);
}

}  // namespace

void test_first_command_outputs_target_inside_pulse_span(void) {
  const uint32_t minPulse = pwmPulseDutyTicks(1000, kFreqHz, kBits);
  const uint32_t maxPulse = pwmPulseDutyTicks(2000, kFreqHz, kBits);
  const uint32_t targetMin = targetForTenths(0, 0, 1800, 1000, 2000);
  const uint32_t targetMax = targetForTenths(1800, 0, 1800, 1000, 2000);

  TEST_ASSERT_TRUE(targetMin >= minPulse && targetMin <= maxPulse);
  TEST_ASSERT_TRUE(targetMax >= minPulse && targetMax <= maxPulse);
  // Old implementation ramped from 0 and emitted 2184 ticks (~666 us) for the first minimum command.
  TEST_ASSERT_TRUE(rampedPwmDuty(targetMin, false, 0, 0, minPulse, maxPulse) >= minPulse);
  TEST_ASSERT_EQUAL_UINT32(targetMin,
                           rampedPwmDuty(targetMin, false, 0, 20000, minPulse, maxPulse));
  TEST_ASSERT_EQUAL_UINT32(targetMax,
                           rampedPwmDuty(targetMax, false, 0, 20000, minPulse, maxPulse));
}

void test_twenty_ms_steps_follow_full_span_over_300ms_ramp(void) {
  const uint32_t minPulse = pwmPulseDutyTicks(1000, kFreqHz, kBits);
  const uint32_t maxPulse = pwmPulseDutyTicks(2000, kFreqHz, kBits);
  const uint32_t target = targetForTenths(1800, 0, 1800, 1000, 2000);
  const uint32_t span = maxPulse - minPulse;
  const uint32_t expectedStep = static_cast<uint32_t>(
      (static_cast<uint64_t>(span) * 20000ULL) / 300000ULL);
  TEST_ASSERT_TRUE(expectedStep > 0);
  TEST_ASSERT_TRUE(expectedStep < span);

  uint32_t duty = minPulse;
  for (int i = 0; i < 15; ++i) {
    const uint32_t next = rampedPwmDuty(target, true, duty, 20000, minPulse, maxPulse);
    TEST_ASSERT_EQUAL_UINT32(duty + expectedStep, next);
    duty = next;
  }
  const uint32_t finalDuty = rampedPwmDuty(target, true, duty, 20000, minPulse, maxPulse);
  TEST_ASSERT_EQUAL_UINT32(target, finalDuty);
}

void test_ramp_respects_reverse_direction_and_completes_by_default_ramp(void) {
  const uint32_t minPulse = pwmPulseDutyTicks(1000, kFreqHz, kBits);
  const uint32_t maxPulse = pwmPulseDutyTicks(2000, kFreqHz, kBits);
  const uint32_t target = targetForTenths(0, 0, 1800, 1000, 2000);

  const uint32_t after20ms =
      rampedPwmDuty(target, true, maxPulse, 20000, minPulse, maxPulse);
  const uint32_t expectedStep = static_cast<uint32_t>(
      (static_cast<uint64_t>(maxPulse - minPulse) * 20000ULL) / 300000ULL);
  TEST_ASSERT_EQUAL_UINT32(maxPulse - expectedStep, after20ms);
  TEST_ASSERT_TRUE(after20ms >= minPulse && after20ms <= maxPulse);

  const uint32_t afterRamp =
      rampedPwmDuty(target, true, maxPulse, 300000, minPulse, maxPulse);
  TEST_ASSERT_EQUAL_UINT32(target, afterRamp);
}

void test_target_duty_rounds_and_saturates(void) {
  TEST_ASSERT_EQUAL_UINT32(0, pwmDutyForPulseUs(0.0, kFreqHz, kBits));
  TEST_ASSERT_EQUAL_UINT32(1, pwmDutyForPulseUs(1e-5, kFreqHz, kBits));
  TEST_ASSERT_EQUAL_UINT32(65535, pwmDutyForPulseUs(1e9, kFreqHz, kBits));
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_first_command_outputs_target_inside_pulse_span);
  RUN_TEST(test_twenty_ms_steps_follow_full_span_over_300ms_ramp);
  RUN_TEST(test_ramp_respects_reverse_direction_and_completes_by_default_ramp);
  RUN_TEST(test_target_duty_rounds_and_saturates);
  return UNITY_END();
}
