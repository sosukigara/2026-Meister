#pragma once

#include <stddef.h>
#include <stdint.h>

// Single source of truth for all firmware tunables.
// Resolution: platformio.ini -D flags override the #ifndef fallbacks below.
//
// Pin table (unit: ESP32 GPIO number):
//   PWM_SERVO_PIN       servo PWM signal output, default GPIO4
//                       [NEEDS VERIFICATION] user specified only the push pin (GPIO19);
//                       GPIO4 mirrors main_board rocker PWM (hal/generated_config.h kRockerPins).
//   PWM_SERVO_PUSH_PIN  push button input, GPIO19, active LOW, internal pull-up, other side to GND
//                       (user requirement: "push ピンは19").
//
// Pulse table (unit: microseconds, 50 Hz period = 20000 us):
//   min 1000 / neutral 1500 / max 2000 are the common hobby-servo defaults.
//   Hard console limiter 500..2500 us covers typical digital servos without exceeding 12.5% duty.
//   [NEEDS VERIFICATION] actual mechanical endpoints of the attached servo.

#ifndef PWM_SERVO_PIN
#define PWM_SERVO_PIN 4
#endif
#ifndef PWM_SERVO_PUSH_PIN
#define PWM_SERVO_PUSH_PIN 19
#endif
#ifndef PWM_SERVO_FREQ_HZ
#define PWM_SERVO_FREQ_HZ 50
#endif
#ifndef PWM_SERVO_RESOLUTION_BITS
#define PWM_SERVO_RESOLUTION_BITS 16
#endif
#ifndef PWM_SERVO_MIN_US
#define PWM_SERVO_MIN_US 1000
#endif
#ifndef PWM_SERVO_MAX_US
#define PWM_SERVO_MAX_US 2000
#endif
#ifndef PWM_SERVO_NEUTRAL_US
#define PWM_SERVO_NEUTRAL_US 1500
#endif
#ifndef PWM_SERVO_STEP_US
#define PWM_SERVO_STEP_US 50
#endif
#ifndef PWM_SERVO_SWEEP_HALF_MS
#define PWM_SERVO_SWEEP_HALF_MS 1000
#endif
#ifndef PUSH_DEBOUNCE_MS
#define PUSH_DEBOUNCE_MS 30
#endif
#ifndef PUSH_LONG_PRESS_MS
#define PUSH_LONG_PRESS_MS 800
#endif
#ifndef PWM_SERVO_BAUD
#define PWM_SERVO_BAUD 115200
#endif

namespace servo_adjust {
namespace config {

constexpr int8_t kServoPin = PWM_SERVO_PIN;
constexpr int8_t kPushPin = PWM_SERVO_PUSH_PIN;
constexpr uint32_t kPwmFreqHz = PWM_SERVO_FREQ_HZ;
constexpr uint8_t kPwmResolutionBits = PWM_SERVO_RESOLUTION_BITS;

constexpr uint16_t kMinPulseUs = PWM_SERVO_MIN_US;
constexpr uint16_t kMaxPulseUs = PWM_SERVO_MAX_US;
constexpr uint16_t kNeutralPulseUs = PWM_SERVO_NEUTRAL_US;
constexpr uint16_t kStepUs = PWM_SERVO_STEP_US;
constexpr uint16_t kSweepHalfPeriodMs = PWM_SERVO_SWEEP_HALF_MS;

constexpr uint32_t kButtonDebounceMs = PUSH_DEBOUNCE_MS;
constexpr uint32_t kButtonLongPressMs = PUSH_LONG_PRESS_MS;

constexpr uint32_t kConsoleBaud = PWM_SERVO_BAUD;
constexpr size_t kConsoleLineCap = 48;
constexpr uint32_t kTelemetryIntervalMs = 100;

constexpr uint16_t kHardMinPulseUs = 500;
constexpr uint16_t kHardMaxPulseUs = 2500;
constexpr uint16_t kMinStepUs = 5;
constexpr uint16_t kMaxStepUs = 500;
constexpr uint32_t kAngleMaxTenths = 1800;

static_assert(kServoPin >= 0 && kServoPin <= 33,
              "PWM_SERVO_PIN must be an output-capable ESP32 GPIO (0..33)");
static_assert(kPushPin >= 0 && kPushPin <= 33 && kPushPin != kServoPin,
              "PWM_SERVO_PUSH_PIN must be an output-capable GPIO distinct from PWM_SERVO_PIN");
static_assert(kMinPulseUs >= kHardMinPulseUs && kMaxPulseUs <= kHardMaxPulseUs,
              "servo min/max pulse must stay within 500..2500 us");
static_assert(kMinPulseUs < kMaxPulseUs, "servo min pulse must be < max pulse");
static_assert(kNeutralPulseUs >= kMinPulseUs && kNeutralPulseUs <= kMaxPulseUs,
              "servo neutral pulse must be within min..max");
static_assert(kStepUs >= kMinStepUs && kStepUs <= kMaxStepUs, "step must be 5..500 us");
static_assert(kSweepHalfPeriodMs >= 10 && kSweepHalfPeriodMs <= 60000,
              "sweep half period must be 10..60000 ms");
static_assert(kButtonLongPressMs > kButtonDebounceMs,
              "long press threshold must exceed debounce time");
static_assert(kPwmFreqHz > 0 && kPwmFreqHz <= 1000, "PWM frequency out of range");
static_assert(kPwmResolutionBits >= 8 && kPwmResolutionBits <= 16,
              "PWM resolution must be 8..16 bits");

}  // namespace config
}  // namespace servo_adjust
