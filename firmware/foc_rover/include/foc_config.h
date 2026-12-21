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

constexpr char kFirmwareVersion[] = "0.4.0";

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
// Cap PWM duty < ~92% so EG2133 high-side bootstrap capacitors always recharge.
constexpr float kDriverVoltageLimitVolts = 11.0f;
constexpr float kUndervoltageVolts = 10.0f;         // start gate; TODO: verify under 12 V load
constexpr float kRuntimeUndervoltageVolts = 9.0f;   // lower than start gate for load sag
constexpr uint32_t kRuntimeUndervoltageMs = 500;
constexpr float kOvervoltageVolts = 14.5f;          // OVP trip aligned with 3S LiPo / 12 V servo rail (foc_sensorless)
constexpr uint32_t kOvervoltageMs = 20;

constexpr float kShuntOhms = 0.01f;
constexpr float kCurrentSenseGain = 50.0f;
// INA240A2 (50 V/V) on 10 mohm shunt (0.5 V/A) clips at +/-3.30 A around 1.65 V bias.
constexpr float kCurrentSenseFullScaleAmps = 3.3f;

// Multi-layer software OC backstops strictly below the +/-3.30 A INA240A2 ADC clip ceiling:
//   - user cap L <= 2.5 A
//   - open-loop / closed-loop OC >= 2.95 A
//   - hard fast trip >= 3.15 A for 5 ms (below 3.30 A ADC clip, debounces single-sample spikes)
//   - combined M0+M1 board total >= 5.8 A for 100 ms
constexpr float kOpenLoopOcTripAmps = 2.95f;
constexpr uint32_t kOpenLoopOcTripMs = 100;

constexpr float kClosedLoopOcTripAmps = 2.95f;
constexpr uint32_t kClosedLoopOcTripMs = 50;

constexpr float kHardOcTripAmps = 3.15f;
constexpr uint32_t kHardOcTripMs = 5;

constexpr float kTotalBoardOcTripAmps = 5.8f;
constexpr uint32_t kTotalBoardOcTripMs = 100;

// Measured Y-equivalent phase resistance (0.074 ohm per phase on LA8308 90KV).
constexpr float kPhaseResistanceOhms = 0.074f;

constexpr int kVinSensePin = 13;
constexpr float kVinDividerRatio = 8.5f;

constexpr int kI2cClockHz = 400000;

// AS5600 registers (ams/Infineon AS5600 datasheet): CONF is volatile; STATUS holds MD/ML/MH.
constexpr uint8_t kAs5600Address = 0x36;
constexpr uint8_t kAs5600ConfRegister = 0x07;
constexpr uint8_t kAs5600ConfFastMask = 0x03;
constexpr uint8_t kAs5600StatusRegister = 0x0B;
constexpr uint8_t kAs5600StatusMdMask = 0x20;  // bit 5: magnet detected
constexpr uint8_t kAs5600StatusMlMask = 0x10;  // bit 4: magnet too weak
constexpr uint8_t kAs5600StatusMhMask = 0x08;  // bit 3: magnet too strong

// SimpleFOC alignSensor() returns success even on PP mismatch; confirm magnets/2 on hardware.
constexpr int kDefaultPolePairs = 20;
constexpr int kConfirmedPolePairs = 20;  // 0 = unconfirmed -> closed loop gated (36N40P)

constexpr bool kAutoAlignOnBoot = false;  // keep wheels still at boot; align via 'C'

constexpr float kCurrentLimitAmps = foc::kCurrentLimitDefault;

constexpr float kOpenLoopVoltageVolts = 0.30f;
constexpr uint32_t kOpenLoopTimeoutMs = 10000;
constexpr uint32_t kOpenLoopCooldownMs = 10000;

constexpr uint32_t kCommandTimeoutMs = 500;  // deadman timeout; PC must resend >= 5 Hz

constexpr float kVoltageLimitVolts = foc::kSafeVoltageMaxV;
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
constexpr float kCsLossResistiveVolts = 2.0f; // resistive drop (vq - back_emf) threshold
constexpr float kCsLossCurrentAmps = 0.2f;
constexpr float kBackEmfVPerRps = 0.387f;    // LA8308 90KV phase-peak (~0.67 / sqrt(3) V/rps)
constexpr uint32_t kCsCheckMs = 200;
constexpr uint32_t kSensorPollIdleMs = 10;

// Closed-loop desync (pole-slip) guard: synchronized FOC keeps |Id| near 0 A.
constexpr float kDesyncIdAmps = 2.5f;
constexpr uint32_t kDesyncMs = 150;

constexpr uint32_t kHealthPeriodMs = 50;
constexpr uint32_t kDiagnoseCooldownMs = 2000;

// Current & velocity loop tuning for LA8308 KV90 (Lq=72.2 uH, R=0.074 ohm) targeting ~150 Hz BW.
constexpr float kPidCurrentP = 0.068f;
constexpr float kPidCurrentI = 70.0f;
constexpr float kPidCurrentRampVps = 500.0f;  // V/s voltage slew limit curbs current spikes
constexpr float kPidCurrentDLimitV = 2.0f;    // d-axis only cancels stray flux; never needs 12 V
constexpr float kPidVelP = 0.2f;
constexpr float kPidVelI = 2.0f;
constexpr float kPidVelD = 0.0f;       // TODO: bench-tune on LA8308 KV90
constexpr float kPidVelRamp = 25.0f;   // rad/s^2 accel ramp prevents torque/inrush spikes
constexpr float kPidAngleP = 8.0f;
constexpr float kLpfCurrentTf = 0.0002f;  // ~800 Hz cutoff avoids phase lag at 140+ Hz electrical
constexpr float kLpfVelTf = 0.010f;    // 10 ms smooths AS5600 I2C velocity quantization noise
constexpr unsigned int kMotionDownsample = 4;  // keep loopFOC() fast for 20-pole-pair sync

constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kTelemetrySlotMs = 10;  // alternate M0/M1 every 10 ms -> 50 Hz/ch, 0-block TX
constexpr bool kTelemetryWhileDisabled = false;

}  // namespace foc_cfg

#endif  // FOC_CONFIG_H
