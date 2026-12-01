#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#include "foc_limits.h"

#if !defined(FOC_ROLE_FRONT) && !defined(FOC_ROLE_MID) && !defined(FOC_ROLE_REAR)
#error "Define exactly one of FOC_ROLE_FRONT / FOC_ROLE_MID / FOC_ROLE_REAR"
#endif

#if (defined(FOC_ROLE_FRONT) + defined(FOC_ROLE_MID) + defined(FOC_ROLE_REAR)) != 1
#error "Exactly one FOC_ROLE_* may be defined"
#endif

namespace foc_cfg {

#if defined(FOC_ROLE_FRONT)
constexpr char kRoleName[] = "FRONT";
#elif defined(FOC_ROLE_MID)
constexpr char kRoleName[] = "MID";
#else
constexpr char kRoleName[] = "REAR";
#endif

constexpr char kFirmwareVersion[] = "0.3.0";

constexpr bool kInvertM0 = false;  // TODO: set per role after bench direction test
constexpr bool kInvertM1 = false;  // TODO: set per role after bench direction test

struct MotorPins {
  int pwm_a;
  int pwm_b;
  int pwm_c;
  int enable;
  int cs_a;
  int cs_b;
  int i2c_bus;
  int i2c_sda;
  int i2c_scl;
};

// MKS ESP32 FOC V2.0 pinout (verified against makerbase-motor/MKS-ESP32FOC V2.0 examples).
constexpr MotorPins kM0Pins{32, 33, 25, 12, 39, 36, 0, 19, 18};
constexpr MotorPins kM1Pins{26, 27, 14, 12, 35, 34, 1, 23, 5};

// M0/M1 share GPIO12 ENABLE on this board.
constexpr int kSharedEnablePin = kM0Pins.enable;
static_assert(kM0Pins.enable == kM1Pins.enable,
              "M0/M1 must share ENABLE; the guard and stop policy assume it");

// Simultaneous dual-channel drive is enabled; any fault or stop still drops shared ENABLE.
constexpr bool kOneChannelAtATime = false;

// Hardware target: MKS ESP32 FOC V2.0 + LA8308 KV90 on 12 V rail.
constexpr float kSupplyVolts = 12.0f;
constexpr float kUndervoltageVolts = 10.0f;         // start gate; TODO: verify under 12 V load
constexpr float kRuntimeUndervoltageVolts = 9.0f;   // lower than start gate for load sag
constexpr uint32_t kRuntimeUndervoltageMs = 500;

constexpr float kShuntOhms = 0.01f;
constexpr float kCurrentSenseGain = 50.0f;
constexpr float kCurrentSenseFullScaleAmps = 6.6f;
constexpr float kAdcSatTripAmps = kCurrentSenseFullScaleAmps * 0.98f;  // 6.468 A
constexpr uint32_t kAdcSatTripMs = 10;  // debounce single-sample switching transients

// Measured 2026-11-09: 0.30 V drew 2.13 A (~0.14 ohm effective path; 0.186 ohm is line-to-line).
constexpr float kPhaseResistanceOhms = 0.14f;

constexpr int kVinSensePin = 13;
constexpr float kVinDividerRatio = 8.5f;

constexpr int kI2cClockHz = 400000;

// AS5600 CONF is volatile; write on every boot before first angle read.
constexpr uint8_t kAs5600Address = 0x36;
constexpr uint8_t kAs5600ConfRegister = 0x07;
constexpr uint8_t kAs5600ConfFastMask = 0x03;

// SimpleFOC alignSensor() returns success even on PP mismatch; confirm magnets/2 on hardware.
constexpr int kDefaultPolePairs = 20;
constexpr int kConfirmedPolePairs = 20;  // 0 = unconfirmed -> closed loop gated (36N40P)

constexpr bool kAutoAlignOnBoot = false;  // keep wheels still at boot; align via 'C'

constexpr float kCurrentLimitAmps = foc::kCurrentLimitDefault;

constexpr float kOpenLoopOcTripAmps = 4.0f;
constexpr uint32_t kOpenLoopOcTripMs = 500;

// 6 A sits at the board's per-channel rating and 0.47 A below the 6.47 A ADC saturation guard.
constexpr float kClosedLoopOcTripAmps = 6.0f;
constexpr uint32_t kClosedLoopOcTripMs = 200;

constexpr float kOpenLoopVoltageVolts = 0.30f;
constexpr uint32_t kOpenLoopTimeoutMs = 10000;
constexpr uint32_t kOpenLoopCooldownMs = 10000;

constexpr uint32_t kCommandTimeoutMs = 500;  // deadman timeout; PC must resend >= 5 Hz

constexpr float kVoltageLimitVolts = 12.0f;
constexpr float kAlignVoltageVolts = 0.30f;

// SimpleFOC velocity_limit is in rad/s.
constexpr float kVelocityLimitRadS = foc::kClosedLoopMaxRps * 6.2831853f;

constexpr uint32_t kGuardTimeoutMs = 500;  // hardware timer ISR drops ENABLE if loop stalls

// Current-sense plausibility thresholds (standstill V/R check and saturated-voltage check).
// Min voltage sits above 12 V inverter dead-time drop to avoid false trips during W 0 hold.
constexpr bool kCurrentSenseCheckEnabled = true;
constexpr float kCsCheckMaxSpeedRad = 1.0f;
constexpr float kCsCheckMinVoltageVolts = 1.0f;
constexpr float kCsCheckMinRatio = 0.25f;
constexpr float kCsLossVoltageVolts = 6.0f;  // > half 12 V rail with ~0 A indicates dead sense
constexpr float kCsLossCurrentAmps = 0.2f;
constexpr uint32_t kCsCheckMs = 200;
constexpr uint32_t kHealthPeriodMs = 50;
constexpr uint32_t kDiagnoseCooldownMs = 2000;

constexpr float kPidCurrentP = 1.0f;
constexpr float kPidCurrentI = 500.0f;
constexpr float kPidVelP = 0.2f;
constexpr float kPidVelI = 2.0f;
constexpr float kPidVelD = 0.0f;       // TODO: bench-tune on LA8308 KV90
constexpr float kPidVelRamp = 30.0f;   // rad/s^2 accel ramp to curb inrush on 0.14 ohm motor
constexpr float kPidAngleP = 8.0f;
constexpr float kLpfCurrentTf = 0.002f;

constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kLineTimeoutMs = 20;
constexpr uint32_t kTelemetryPeriodMs = 20;  // 50 Hz; ~7.5 kB/s across both channels
constexpr bool kTelemetryWhileDisabled = false;

}  // namespace foc_cfg

#endif  // FOC_CONFIG_H
