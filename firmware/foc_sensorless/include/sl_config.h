#ifndef SL_CONFIG_H
#define SL_CONFIG_H

#include <cstdint>

// 1 = Plan A (MXLEMMINGObserverSensor + foc_current), 0 = Plan B (velocity_openloop + outer AS5600 PID)
#ifndef USE_SENSORLESS_OBSERVER
#define USE_SENSORLESS_OBSERVER 1
#endif

// Single-channel test target: 0 = M0 (left), 1 = M1 (right)
#ifndef FOC_ACTIVE_CHANNEL
#define FOC_ACTIVE_CHANNEL 0
#endif

static_assert(FOC_ACTIVE_CHANNEL == 0 || FOC_ACTIVE_CHANNEL == 1,
              "FOC_ACTIVE_CHANNEL must be 0 (M0) or 1 (M1)");

namespace sl_cfg {

constexpr char kFirmwareVersion[] = "0.1.0";

struct ChannelPins {
  int pwm_a;
  int pwm_b;
  int pwm_c;
  int enable;
  int cs_a;
  int cs_b;
  int i2c_bus;
  int i2c_sda;
  int i2c_scl;
  const char* name;
};

// MKS ESP32 FOC V2.0 pinout (verified against firmware/foc_rover/include/foc_config.h).
constexpr ChannelPins kM0Pins{32, 33, 25, 12, 39, 36, 0, 19, 18, "M0"};
constexpr ChannelPins kM1Pins{26, 27, 14, 12, 35, 34, 1, 23, 5, "M1"};
constexpr ChannelPins kActivePins = (FOC_ACTIVE_CHANNEL == 0) ? kM0Pins : kM1Pins;
constexpr ChannelPins kInactivePins = (FOC_ACTIVE_CHANNEL == 0) ? kM1Pins : kM0Pins;
constexpr int kSharedEnablePin = 12;

// Power rail & INA240A2 inline current sense (R010 = 10 mOhm confirmed on hardware 2026-12-02, x50 gain -> +/-3.3 A).
constexpr float kSupplyVolts = 12.0f;
// Keep driver PWM ceiling at 11 V (centered at 5.5 V) so motor_.voltage_limit (2-3 V) never clips
// in setPwm() (which would corrupt MXLEMMINGObserverSensor's Ualpha/Ubeta) and EG2133 bootstrap recharges.
constexpr float kDriverVoltageLimitV = 11.0f;
constexpr float kUndervoltageStartVolts = 10.0f;
constexpr float kUndervoltageRunVolts = 9.0f;
constexpr uint32_t kUndervoltageRunMs = 500;
constexpr int kVinSensePin = 13;
constexpr float kVinDividerRatio = 8.5f;

constexpr float kShuntOhms = 0.01f;
constexpr float kCurrentSenseGain = 50.0f;
constexpr float kShuntFullScaleAmps = 3.3f;

// Keep limits strictly below the +/-3.3 A INA240A2 saturation ceiling during bring-up.
constexpr float kCurrentLimitDefaultA = 2.0f;
constexpr float kCurrentLimitMinA = 0.5f;
constexpr float kCurrentLimitMaxA = 2.5f;

// Start safely at 2.5 V; allow raising up to 8.0 V via 'V' once Step 3 passes (600 RPM LA8308 needs ~6.7 V BEMF).
constexpr float kVoltageLimitDefaultV = 2.5f;
constexpr float kVoltageLimitMinV = 1.0f;
constexpr float kVoltageLimitMaxV = 8.0f;

// Software OC backstops below the 3.3 A ADC clip point.
constexpr uint32_t kOcPollPeriodMs = 2;  // 500 Hz raw-phase OC poll (keeps extra ADC reads out of fast loopFOC)
constexpr float kOcTripAmps = 2.95f;
constexpr uint32_t kOcTripMs = 50;
constexpr float kHardOcTripAmps = 3.15f;
constexpr uint32_t kHardOcTripMs = 5;

// LA8308 90KV defaults (official datasheet PDF: 36N40P = 20 PP; Robu.in web table's 36N42P contradicts its own PDF).
// Runtime override via 'P' remains available.
constexpr int kDefaultPolePairs = 20;
constexpr float kDefaultKvRating = 90.0f;
// Phase-to-neutral (Y-equivalent) defaults required by MXLEMMINGObserverSensor's Ualpha - R*Ia equation:
//   - Datasheet L-L R = 0.186 ohm -> R_ph = 0.093 ohm; ODrive LA8308 KV90 measured R_ph = 0.1099 ohm,
//     L_ph = 63.1 uH (discourse.odriverobotics.com/t/11788). Refine on hardware via Step 2 ('2').
constexpr float kDefaultPhaseResistanceOhms = 0.110f;
constexpr float kDefaultPhaseInductanceH = 0.0000631f;

// Sanity check bounds for Step 2 characteriseMotor() on LA8308 KV90 (phase-to-neutral).
constexpr float kExpectedRphMinOhms = 0.08f;
constexpr float kExpectedRphMaxOhms = 0.18f;
constexpr float kExpectedLphMinH = 0.000040f;
constexpr float kExpectedLphMaxH = 0.000100f;

// Safe DC excitation voltages for LA8308 (R_ph ~0.11 ohm -> Ud=0.22 V ~ 2.0 A, Ud=0.30 V ~ 2.7 A < 3.3 A clip).
constexpr float kProbeVoltageV = 0.22f;
constexpr float kCharVoltageDefaultV = 0.22f;
constexpr float kCharVoltageMinV = 0.10f;
constexpr float kCharVoltageMaxV = 0.30f;
constexpr float kAlignVoltageV = 0.28f;
// SimpleFOC 2.4.0 runs velocity_openloop with foc_current torque regulation:
// current_limit caps startup phase current while voltage_limit provides BEMF headroom during ramp.
constexpr float kOpenLoopCurrentDefaultA = 1.5f;
constexpr float kOpenLoopCurrentMinA = 0.5f;
constexpr float kOpenLoopCurrentMaxA = 2.2f;

// Mechanical transmission: 1/20 reduction between motor shaft and wheel-mounted AS5600.
constexpr float kGearRatio = 20.0f;
constexpr bool kInvertWheelEncoderDefault = false;  // Toggle at runtime with 'F' if gear stage reverses sign
constexpr float kMaxMotorRps = 12.0f;  // Headroom below ~13.8 rps 12 V plateau (0.60 wheel rps = 36 wheel RPM)
constexpr float kMaxWheelRps = kMaxMotorRps / kGearRatio;

// Startup & observer handoff state machine thresholds (motor-shaft rad/s).
// 100 ms lock + ~200 ms ramp to 16 rad/s (~2.55 rps, 1.70 V BEMF -> 0.8 V headroom at 2.5 V limit) + 80 ms hold -> ~0.38 s.
constexpr uint32_t kAlignLockMs = 100;
constexpr float kStartupAccelRadS2 = 80.0f;       // Fast, slip-free kick to handoff speed
constexpr float kHandoffMotorRadS = 16.0f;        // ~2.55 rps motor (~1.70 V BEMF on 90KV)
constexpr float kHandoffObsStableRadS = 12.0f;    // Observer must track above this before handoff
constexpr uint32_t kHandoffHoldMs = 80;           // Continuous tracking required before handoff
constexpr uint32_t kStartupTimeoutMs = 3500;      // Abort startup if observer never locks
constexpr uint32_t kHandoffGraceMs = 200;         // Ignore 1-tick LPF_velocity zero right after handoff
constexpr float kClosedLoopMinRadS = 8.0f;        // Below this speed, fall back to open-loop ramp

// Outer wheel-side AS5600 loop (50 Hz) & stall/desync detection.
constexpr uint32_t kOuterLoopPeriodMs = 20;       // 50 Hz
constexpr float kOuterVelP = 1.5f;                // Motor rad/s trim per wheel rad/s error
constexpr float kOuterVelI = 4.0f;
constexpr float kOuterTrimMaxMotorRadS = 20.0f;
constexpr float kWheelVelFilterAlpha = 0.25f;     // Low-pass smooths 12-bit step quantization

constexpr float kStallCmdMinWheelRadS = 0.30f;    // Only check stall above ~0.05 wheel rps
constexpr float kStallErrWheelRadS = 0.25f;       // Command vs measured wheel speed divergence
constexpr uint32_t kStallDetectMs = 600;
constexpr uint8_t kMaxResyncAttempts = 3;

// Inner FOC current / velocity loop initial gains for LA8308 @ 12 V.
constexpr float kPidCurrentP = 0.8f;
constexpr float kPidCurrentI = 300.0f;
constexpr float kPidCurrentRampVps = 400.0f;
constexpr float kPidVelP = 0.12f;
constexpr float kPidVelI = 1.2f;
constexpr float kPidVelRamp = 25.0f;
constexpr float kLpfCurrentTf = 0.002f;
constexpr float kLpfVelTf = 0.015f;
constexpr unsigned int kMotionDownsample = 4;

// AS5600 I2C constants (ams/Infineon datasheet).
constexpr int kI2cClockHz = 400000;
constexpr uint8_t kAs5600Address = 0x36;
constexpr uint8_t kAs5600ConfReg = 0x07;
constexpr uint8_t kAs5600ConfFastMask = 0x03;
constexpr uint8_t kAs5600StatusReg = 0x0B;
constexpr uint8_t kAs5600RawAngleHiReg = 0x0C;
constexpr uint8_t kAs5600StatusMdMask = 0x20;
constexpr uint8_t kAs5600StatusMlMask = 0x10;
constexpr uint8_t kAs5600StatusMhMask = 0x08;

// Watchdog & telemetry.
constexpr uint32_t kGuardTimeoutMs = 500;
constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kTelemetryPeriodMs = 50;  // 20 Hz non-blocking telemetry

}  // namespace sl_cfg

#endif  // SL_CONFIG_H
