#ifndef SL_CONFIG_H
#define SL_CONFIG_H

#include <cstdint>

#include "sl_power_profile.h"

// 1 = Hybrid Observer (Adaptive I/f low-speed + Active-Flux Ortega PLL closed-loop), 0 = Plan B (open-loop only)
#ifndef USE_SENSORLESS_OBSERVER
#define USE_SENSORLESS_OBSERVER 1
#endif

// 1 = Dual-channel simultaneous M0+M1 (umeonigiri_foc_bridge compatible), 0 = Single-channel bench test
#ifndef FOC_DUAL_CHANNEL
#define FOC_DUAL_CHANNEL 0
#endif

// Single-channel test target: 0 = M0 (left), 1 = M1 (right)
#ifndef FOC_ACTIVE_CHANNEL
#define FOC_ACTIVE_CHANNEL 0
#endif

#ifndef FOC_ROLE_NAME
#define FOC_ROLE_NAME "BENCH"
#endif

static_assert(FOC_ACTIVE_CHANNEL == 0 || FOC_ACTIVE_CHANNEL == 1,
              "FOC_ACTIVE_CHANNEL must be 0 (M0) or 1 (M1)");

namespace sl_cfg {

constexpr char kFirmwareVersion[] = "0.6.0";
constexpr char kRoleName[] = FOC_ROLE_NAME;
constexpr uint32_t kCmdTimeoutMs = 500;  // Deadman timeout for bridge W commands in dual-channel mode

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

// Power rail: 12 V / 6 A (72 W) supply ceiling + INA240A2 inline current sense (R010 = 10 mOhm, x50 -> +/-3.3 A).
constexpr float kSupplyVolts = 12.0f;
constexpr float kSupplyMaxTotalAmps = 6.0f;
// Per-motor DC bus current cap: 2.5 A (30 W) for single-wheel bench; 0.85 A (10.2 W x 6 = 5.1 A + logic < 6 A) for 6WD.
constexpr float kMaxBusCurrentDefaultA = 2.5f;
constexpr float kMaxBusCurrentSixWheelA = 0.85f;
constexpr float kMaxBusCurrentMinA = 0.5f;
constexpr float kMaxBusCurrentMaxA = 3.0f;
constexpr float kBusPowerMarginFactor = 1.75f;  // 1.5x 3-phase amplitude-invariant Clarke/Park / ~0.86 inverter eta
constexpr float kBusVoltageFloorV = 1.5f;       // Preserves full low-speed climbing torque below 1.5 V

// Keep driver PWM ceiling at 11 V (centered at 5.5 V) so motor_.voltage_limit never clips
// in setPwm() (which would corrupt MXLEMMINGObserverSensor's Ualpha/Ubeta) and EG2133 bootstrap recharges.
constexpr float kDriverVoltageLimitV = 11.0f;
// Voltage safety thresholds (UVLO / OVP / foldback) come from sl_cfg::PowerProfile
// (sl_power_profile.h) so bench and 3S LiPo profiles cannot drift apart.
constexpr uint32_t kAs5600LostFaultMs = 200;  // Sustained wheel AS5600 I2C loss before fault
constexpr int kVinSensePin = 13;
constexpr float kVinDividerRatio = 8.5f;

constexpr float kShuntOhms = 0.01f;
constexpr float kCurrentSenseGain = 50.0f;
constexpr float kShuntFullScaleAmps = 3.3f;

// Keep limits strictly below the +/-3.3 A INA240A2 saturation ceiling.
constexpr float kCurrentLimitDefaultA = 2.0f;
constexpr float kCurrentLimitMinA = 0.5f;
constexpr float kCurrentLimitMaxA = 2.5f;

// 5.5 V gives clean BEMF headroom past 12.5 wheel RPM (~2.8 V BEMF) while capping 6WD power on 12 V 6 A.
constexpr float kVoltageLimitDefaultV = 5.5f;
constexpr float kVoltageLimitMinV = 1.0f;
constexpr float kVoltageLimitMaxV = 8.0f;

// Software OC backstops below the 3.3 A ADC clip point.
constexpr uint32_t kOcPollPeriodMs = 2;  // 500 Hz raw-phase OC poll (keeps extra ADC reads out of fast loopFOC)
constexpr float kOcTripAmps = 2.95f;
constexpr uint32_t kOcTripMs = 50;
constexpr float kHardOcTripAmps = 3.15f;
constexpr uint32_t kHardOcTripMs = 5;

// LA8308 90KV defaults (official datasheet PDF: 36N40P = 20 PP; runtime override via 'P' remains available).
constexpr int kDefaultPolePairs = 20;
constexpr float kDefaultKvRating = 90.0f;
// Phase-to-neutral (Y-equivalent) defaults required by MXLEMMINGObserverSensor's Ualpha - R*Ia equation.
// Measured on the bench LA8308 KV90 2026-12-03 (MKS ESP32 FOC V2.0, 12 V, 0.22 V characteriseMotor):
//   R_ph 0.0760 -> 0.0734 ohm and Lq 0.0705 -> 0.0722 mH over two runs; defaults use the second pair.
// These supersede the datasheet/ODrive references (R_ph 0.093-0.110 ohm, L_ph 63.1 uH), which run
// ~45% high on R_ph for this motor and bias the observer's Ualpha - R*Ia term.
constexpr float kDefaultPhaseResistanceOhms = 0.074f;
constexpr float kDefaultLdH = 0.0000450f;             // Measured Step 2 LA8308 d-axis inductance (2026-12-03)
constexpr float kDefaultLqH = 0.0000722f;             // Measured Step 2 LA8308 q-axis inductance (2026-12-03, Lq/Ld ~ 1.6)
constexpr float kDefaultPhaseInductanceH = kDefaultLqH;

// Observer-side & inverter-output dead-time + parasitic resistance compensation.
// EG2133 dead-time voltage error (~0.20 V) exceeds I*R_ph (~0.11 V at 1.5 A); tune via 'J' or 'D'.
constexpr float kDeadTimeVoltsDefault = 0.20f;
constexpr float kDeadTimeVoltsMin = 0.0f;
constexpr float kDeadTimeVoltsMax = 0.60f;
constexpr float kDeadTimeCurrentThreshA = 0.15f;
constexpr bool kEnableOutputDeadTimeComp = true;
constexpr float kExtraResistanceOhms = 0.025f;        // Shunt (0.01 ohm) + MOSFET Rds(on) + wiring

// Real-time VIN scaling bounds for observer voltage normalization (handles 3S LiPo / CC supply sag).
constexpr float kVinScaleMin = 0.65f;
constexpr float kVinScaleMax = 1.35f;

// MTPA (Maximum Torque Per Ampere) exploiting LA8308 saliency (Ld=45 uH < Lq=72.2 uH).
constexpr bool kEnableMtpaDefault = true;
constexpr float kMtpaMaxNegIdA = 0.80f;

// Dual-feedback unified closed-loop speed controller (P on backlash-free observer, I on drift-free AS5600).
constexpr float kDualVelKp = 0.12f;                   // [A / (motor rad/s)]
constexpr float kDualVelKi = 1.60f;                   // [A / (motor rad)]
constexpr float kDualVelKb = 4.0f;                    // Back-calculation anti-windup [1/s]
constexpr float kDualVelIqSlewAPerS = 25.0f;          // Limits iq* steps to prevent +/-3.3 A INA240 spikes

// Two-point no-load flux & dead-time auto-identification ('J' command, using AS5600 true speed).
constexpr float kIdLowMotorRps = 3.0f;
constexpr float kIdHighMotorRps = 6.0f;
constexpr uint32_t kIdSettleMs = 900;
constexpr uint32_t kIdSampleMs = 600;
constexpr float kIdCurrentA = 1.2f;

// Active-Flux Ortega observer + 2nd-order PLL + AS5600 velocity guidance + d-axis LESO.
constexpr float kOrtegaGainRadS = 1200.0f;            // Normalized flux-norm convergence rate [rad/s]
constexpr float kOrtegaGainMinRadS = 100.0f;
constexpr float kOrtegaGainMaxRadS = 5000.0f;
constexpr float kPllBandwidthRadS = 180.0f;           // ~28.6 Hz electrical PLL bandwidth
constexpr float kPllDamping = 0.85f;
constexpr float kPllEncGuideGainRadS = 12.0f;         // Low-bandwidth AS5600 speed guide into PLL integrator
constexpr float kLesoDisturbanceGainRadS = 40.0f;     // Bounded d-axis disturbance voltage observer [rad/s]
constexpr float kLesoDisturbanceLimitV = 0.35f;

// I/f active power damping, BEMF + d-q decoupling feedforward, and adaptive I/f current.
constexpr float kIfDampingGainRadSPerW = 0.35f;       // Motor rad/s correction per W of AC power ripple
constexpr float kIfDampingLpfHz = 3.0f;               // DC baseline cutoff (preserves zero steady-state speed error)
constexpr float kIfDampingMaxDeltaRadS = 8.0f;
constexpr float kIfLoadCurrentMargin = 1.35f;         // Torque-angle safety margin over power-estimated Iq_load
constexpr float kBemfFfScale = 0.85f;
constexpr float kDecouplingFfScale = 0.85f;
constexpr float kFeedForwardVoltageMaxRatio = 0.75f;

// Sanity check bounds for Step 2 characteriseMotor() on LA8308 KV90 (phase-to-neutral).
constexpr float kExpectedRphMinOhms = 0.06f;
constexpr float kExpectedRphMaxOhms = 0.18f;
constexpr float kExpectedLphMinH = 0.000040f;
constexpr float kExpectedLphMaxH = 0.000100f;

// Safe DC excitation voltages for LA8308 (R_ph ~0.11 ohm -> Ud=0.22 V ~ 2.0 A, Ud=0.30 V ~ 2.7 A < 3.3 A clip).
constexpr float kProbeVoltageV = 0.22f;
constexpr float kCharVoltageDefaultV = 0.22f;
constexpr float kCharVoltageMinV = 0.10f;
constexpr float kCharVoltageMaxV = 0.30f;
constexpr float kAlignVoltageV = 0.28f;

// 6-vector Pulse IPD (Initial Position Detection) exploiting LA8308 saliency (Ld=45 uH < Lq=72.2 uH).
// At 0.28 V, steady-state DC ceiling is ~1.87 A (< 3.3 A INA240 clip even if stalled), while 350 us
// pulse yields ~40% d/q current contrast (tau_d ~ 450 us vs tau_q ~ 722 us). ★要確認★ on bench via 'X'.
constexpr bool kEnablePulseIpdDefault = true;
constexpr float kIpdPulseVoltageV = 0.28f;
constexpr uint32_t kIpdPulseUs = 350;
constexpr uint32_t kIpdSettleUs = 2500;
constexpr float kIpdMinConfidence = 0.05f;

// Dynamic low-speed I/f current: stay cool at idle/no-load, boost smoothly when AS5600 detects climbing lag.
// Lower idle baseline (0.55 A) cuts no-load copper loss by ~63% vs 0.9 A while keeping fast load boost.
constexpr float kOpenLoopCurrentIdleA = 0.55f;
constexpr float kOpenLoopCurrentDefaultA = 1.5f;
constexpr float kOpenLoopCurrentMinA = 0.5f;
constexpr float kOpenLoopCurrentMaxA = 2.2f;
constexpr float kOpenLoopBoostGainAPerWheelRadS = 2.5f;
constexpr float kOpenLoopBoostDeadbandWheelRadS = 0.08f;  // > 1 LSB at 50 Hz (0.077 rad/s) to avoid I/f chatter

// Low-speed I/f slip slowback: temporarily lowers synchronous frequency if wheel lags heavily under load.
constexpr float kIfSlipSlowbackThreshWheelRadS = 0.22f;
constexpr float kIfSlipSlowbackGain = 1.0f;
constexpr float kIfSlipSlowbackMinScale = 0.55f;

// Dual-channel same-axle cooperative slowdown when peer falls back to I/f or triggers RESYNC.
constexpr float kDualPeerFallbackScale = 0.65f;

// Mechanical transmission: 1/20 reduction between motor shaft and wheel-mounted AS5600.
constexpr float kGearRatio = 20.0f;
constexpr bool kInvertWheelEncoderDefault = true;  // Measured 2026-12-03: direct-drive AS5600 reads opposite to cmd
constexpr float kMaxMotorRps = 12.0f;  // Headroom below ~13.8 rps 12 V plateau (0.60 wheel rps = 36 wheel RPM)
constexpr float kMaxWheelRps = kMaxMotorRps / kGearRatio;

// Hybrid startup, phase-synchronized observer handoff, and hysteresis fallback thresholds (motor-shaft rad/s).
// 1 wheel RPM = 2.0944 motor rad/s at 1:20 reduction.
constexpr uint32_t kAlignLockMs = 100;
constexpr float kStartupAccelRadS2 = 80.0f;       // Fast, slip-free ramp up to handoff speed
constexpr float kDecelSlewRadS2 = 35.0f;          // Gentler decel ramp to avoid regen OVP on 12 V 6 A supply
constexpr float kHandoffMotorRadS = 15.7f;        // ~2.50 motor rps (~7.5 wheel RPM); avoids 3.82->3.0 rps jump
constexpr float kHandoffObsStableRadS = 12.0f;    // ~1.91 motor rps observer velocity lock minimum
constexpr float kHandoffWheelMinRadS = 0.60f;     // ~1.91 motor rps AS5600 confirmation when outer loop is ON
constexpr uint32_t kHandoffHoldMs = 200;          // 200 ms observer warm-up & phase convergence window
constexpr uint32_t kStartupTimeoutMs = 4000;      // Abort startup if observer never locks
constexpr uint32_t kHandoffGraceMs = 200;         // Ignore 1-tick LPF_velocity transient right after handoff

// SimpleFOC 2.4.0 velocity_openloop drives +q-axis current (theta_ol + pi/2):
// rotor flux (theta_obs) equilibrates near +90 deg at no load, shifting toward 0 deg (fwd load) or +180 deg (rev load).
constexpr float kPhaseFwdMinRad = 0.2618f;        // +15 deg
constexpr float kPhaseFwdMaxRad = 1.9199f;        // +110 deg
constexpr float kPhaseRevMinRad = 1.2217f;        // +70 deg
constexpr float kPhaseRevMaxRad = 2.8798f;        // +165 deg
constexpr float kPhaseJitterMaxRad = 0.2618f;     // +/-15 deg phase convergence tolerance
constexpr float kPhaseFilterAlpha = 0.30f;

// Hysteresis lower bounds & pre-emptive desync guard: fall back smoothly to I/f before BEMF collapses or OC trips.
constexpr float kClosedLoopMinRadS = 12.6f;       // ~2.00 motor rps (~6.0 wheel RPM) command lower bound
constexpr float kFallbackWheelMinRadS = 0.50f;    // ~1.59 motor rps AS5600 measured speed fallback bound
constexpr uint32_t kFallbackHoldMs = 100;         // Debounce brief load dips before soft I/f fallback
constexpr float kFallbackLeadAngleRad = 0.6109f;  // +35 deg electrical lead preserves climbing torque on I/f fallback
constexpr float kHandoffVelMatchMinRadS = 4.0f;   // Minimum observer vs AS5600*gear tolerance at handoff
constexpr float kHandoffVelMatchRatio = 0.25f;    // Relative speed agreement tolerance at handoff
constexpr float kHandoffFluxMinRatio = 0.75f;     // Active-flux norm must converge within 75..125% of psi_m
constexpr float kHandoffFluxMaxRatio = 1.25f;
constexpr float kDesyncIdMaxA = 1.60f;            // Pre-emptive desync fallback before OC_HARD (3.15 A)
constexpr float kDesyncVelErrRadS = 12.0f;        // Observer vs AS5600*gear divergence threshold in closed-loop
constexpr uint32_t kDesyncDetectMs = 80;          // Fast debounce for pre-emptive soft fallback
constexpr float kHandoffCurrentFfMaxRatio = 0.85f;
constexpr uint32_t kHandoffCurrentFfDecayMs = 300;  // Linearly hand torque from FF to PID_velocity integrator
constexpr uint32_t kMaxClimbingOpenLoopMs = 15000;
// F1: low-speed heavy climb progress threshold (was 0.15; 0.04 = ~0.38 wheel RPM).
constexpr float kClimbingProgressWheelRadS = 0.04f;  // Emit warning if observer never locks during sustained I/f climb

// Outer wheel-side AS5600 loop (100 Hz) & stall/desync detection.
// Low-bandwidth outer PI (~3-6 Hz) avoids exciting 1/20 gearbox backlash while driving steady error to 0.
constexpr uint32_t kOuterLoopPeriodMs = 10;       // 100 Hz (~0.12 ms I2C read @ 400 kHz)
constexpr float kOuterVelP = 1.2f;                // Motor rad/s trim per wheel rad/s error
constexpr float kOuterVelI = 3.0f;
constexpr float kOuterTrimMaxMotorRadS = 20.0f;
constexpr float kAs5600Alpha = 0.32f;             // 2nd-order alpha-beta filter gains @ 100 Hz
constexpr float kAs5600Beta = 0.055f;

constexpr float kStallCmdMinWheelRadS = 0.30f;    // Only check stall above ~0.05 wheel rps
constexpr float kStallErrWheelRadS = 0.25f;       // Command vs measured wheel speed divergence
constexpr uint32_t kStallDetectMs = 600;
constexpr uint32_t kReversalGraceMs = 300;        // Suppress false stall while 1/20 gearbox takes up backlash
constexpr uint8_t kMaxResyncAttempts = 3;
constexpr uint32_t kResyncClearCleanMs = 10000;   // Reset accumulated resync_count_ after 10 s of clean running

// Inner FOC current / velocity loop defaults (LA8308 measured R_ph=0.075 ohm, Lq=71 uH; auto-tuned from loopFOC Hz).
constexpr float kCurrentBwRatioOfLoopFoc = 0.06f;  // 6% of measured loopFOC() frequency (within 5-10% spec)
constexpr float kCurrentBwMinHz = 120.0f;
constexpr float kCurrentBwDefaultHz = 150.0f;
constexpr float kCurrentBwMaxHz = 400.0f;
constexpr float kPidCurrentP = 0.10f;
constexpr float kPidCurrentI = 175.0f;
constexpr float kPidCurrentRampVps = 400.0f;
constexpr float kPidVelP = 0.12f;
constexpr float kPidVelI = 1.2f;
constexpr float kPidVelRamp = 15.0f;
constexpr float kLpfCurrentTf = 0.00013f;
constexpr float kLpfVelTf = 0.015f;
// 0 keeps FOCMotor::move() running every loopFOC() tick so the open-loop shaft angle never goes
// stale. move() returns early while motion_cnt < motion_downsample, and motor_.electrical_angle is
// only refreshed when move() reaches velocityOpenloop(); with 4 the angle lagged up to 21 deg at
// 6536 Hz / 76.4 Hz electrical, which is what the 15 deg phase-jitter gate was seeing.
constexpr unsigned int kMotionDownsample = 0;

// AS5600 I2C constants (ams/Infineon datasheet). 100 kHz leaves rise-time noise margin on the
// ~20 cm wheel-sensor cable while still fitting a 2-byte read inside the 10 ms loop.
constexpr int kI2cClockHz = 100000;  // ★要確認★ 20 cm cable bench validation pending
constexpr uint32_t kI2cTimeoutMs = 5;
constexpr uint8_t kAs5600Address = 0x36;
constexpr uint8_t kAs5600ConfReg = 0x07;
constexpr uint8_t kAs5600ConfFastMask = 0x03;
constexpr uint8_t kAs5600StatusReg = 0x0B;
constexpr uint8_t kAs5600RawAngleHiReg = 0x0C;
constexpr uint8_t kAs5600StatusMdMask = 0x20;
constexpr uint8_t kAs5600StatusMlMask = 0x10;
constexpr uint8_t kAs5600StatusMhMask = 0x08;

// AS5600 noise hardening (★要確認★ thresholds pending 20 cm bench measurements).
constexpr int kAs5600ReadAttempts = 3;               // 2-of-3 consistent reads, early accept on match
constexpr int kAs5600ReadMatchToleranceCounts = 4;   // Allows wheel motion between attempted reads
constexpr float kAs5600MaxTrackCountsPerSec = 8192.0f;  // 2.0 wheel rps = 3.3x 0.6 rps operating max
constexpr float kAs5600TrackSlackCounts = 8.0f;
// Step to 0.6 wheel rps peaks the alpha-beta residual near 0.079 rad before velocity converges.
constexpr float kAs5600ResidualGateRad = 0.10f;
constexpr uint8_t kAs5600FailStreak = 3;              // 3 samples at 100 Hz ~= 30 ms
constexpr uint8_t kAs5600BusRecoveryFailStreak = 3;
constexpr int kI2cRecoverSclPulses = 9;
constexpr uint32_t kI2cRecoverHalfPeriodUs = 5;       // ~100 kHz recovery clock

// Dual-core FreeRTOS background task (Core 0: AS5600 I2C + VIN; Core 1: jitter-free loopFOC).
constexpr int kIoTaskCore = 0;
constexpr uint32_t kIoTaskStackBytes = 3072;
constexpr int kIoTaskPriority = 1;

// Watchdog & telemetry.
constexpr uint32_t kGuardTimeoutMs = 500;
constexpr uint32_t kSerialBaud = 460800;  // Binary CRC protocol (CLI still works at 460800)
constexpr uint32_t kTelemetryPeriodMs = 50;  // 20 Hz non-blocking telemetry

}  // namespace sl_cfg

#endif  // SL_CONFIG_H
