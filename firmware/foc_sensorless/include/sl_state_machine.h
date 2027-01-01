#ifndef SL_STATE_MACHINE_H
#define SL_STATE_MACHINE_H

#include <cstdint>

#include "sl_config.h"

namespace sl_ctrl {

enum class DriveState : uint8_t {
  IDLE = 0,
  ALIGN_LOCK = 1,
  OPENLOOP_RAMP = 2,
  CLOSEDLOOP_OBSERVER = 3,
  OPENLOOP_GUIDED = 4,
  FAULT = 5
};

enum class FaultReason : uint8_t {
  NONE = 0,
  STARTUP_TIMEOUT = 1,
  STALL_MAX_RESYNC = 2,
  EXTERNAL_FAULT = 3
};

struct StateInput {
  uint32_t now_ms = 0;
  float cmd_motor_rad_s = 0.0f;     // Desired motor-shaft velocity (wheel_rad_s * gear_ratio)
  float observer_rad_s = 0.0f;      // Estimated motor-shaft velocity from MXLEMMING observer
  float wheel_meas_rad_s = 0.0f;    // Measured wheel-shaft velocity from independent AS5600
  float phase_err_rad = 1.5707963f; // wrap(observer_el - openloop_el); +pi/2 at no-load I/f sync
  bool phase_valid = true;          // False until observer has run at least once
  float flux_norm_ratio = 1.0f;     // Active-flux norm / psi_m (must converge near 1.0 before handoff)
  float id_meas_a = 0.0f;           // Measured d-axis current for pre-emptive desync guard
  float openloop_current_max_a = sl_cfg::kOpenLoopCurrentDefaultA;
  float decel_slew_rad_s2 = sl_cfg::kDecelSlewRadS2;
  float active_power_w = 0.0f;      // Mechanical active power for pre-emptive adaptive I/f current
  float flux_linkage_wb = 0.00306f; // Motor flux linkage for power-based Iq_load estimate
  int pole_pairs = sl_cfg::kDefaultPolePairs;
  bool outer_loop_enabled = false;  // Step 3: false (bare motor), Step 4: true (AS5600 integrated)
  bool as5600_ok = false;
  bool use_observer = true;         // true = Hybrid Observer, false = Plan B open-loop
};

struct StateOutput {
  DriveState state = DriveState::IDLE;
  FaultReason fault = FaultReason::NONE;
  bool motor_enabled = false;
  bool closed_loop = false;         // true -> foc_current velocity, false -> velocity_openloop I/f
  float motor_target_rad_s = 0.0f;  // Target fed to motor.move()
  float openloop_current_a = sl_cfg::kOpenLoopCurrentDefaultA;  // Dynamic I/f current setpoint
  float outer_trim_rad_s = 0.0f;
  uint8_t resync_count = 0;
  bool state_changed = false;
  bool resync_triggered = false;
  bool soft_fallback_triggered = false;    // True on smooth CLOSEDLOOP -> I/f fallback without ALIGN_LOCK stop
  bool desync_fallback_triggered = false;  // True when pre-emptive desync guard triggered soft fallback
  bool observer_lock_slow = false;         // One-shot warning when climbing I/f exceeds kMaxClimbingOpenLoopMs
};

// Pure C++ state machine for hybrid I/f <-> sensorless observer control, outer AS5600 PI, and stall protection.
class DriveStateMachine {
 public:
  void reset();
  void latchExternalFault();
  void clearFault();

  StateOutput step(const StateInput& in);

  DriveState state() const { return state_; }
  FaultReason fault() const { return fault_; }
  uint8_t resyncCount() const { return resync_count_; }

 private:
  void enterState(DriveState next, uint32_t now_ms, StateOutput& out);
  float computeOuterTrim(const StateInput& in, float dt_s);
  float computeDynamicOpenLoopCurrent(const StateInput& in) const;
  bool checkPhaseSynced(const StateInput& in);
  bool checkStall(const StateInput& in);

  DriveState state_ = DriveState::IDLE;
  FaultReason fault_ = FaultReason::NONE;
  uint32_t state_enter_ms_ = 0;
  uint32_t last_step_ms_ = 0;
  bool has_last_step_ = false;

  float ramp_vel_rad_s_ = 0.0f;
  uint32_t obs_stable_since_ms_ = 0;
  bool obs_stable_ = false;
  float phase_err_lpf_ = 0.0f;
  bool has_phase_lpf_ = false;

  bool fallback_low_active_ = false;
  uint32_t fallback_low_since_ms_ = 0;
  bool desync_active_ = false;
  uint32_t desync_since_ms_ = 0;

  float outer_integrator_ = 0.0f;
  bool stall_active_ = false;
  uint32_t stall_since_ms_ = 0;
  uint8_t resync_count_ = 0;
  bool clean_run_active_ = false;
  uint32_t clean_run_since_ms_ = 0;
  int8_t last_cmd_sign_ = 0;
  bool reversal_grace_active_ = false;
  uint32_t reversal_since_ms_ = 0;
  uint32_t openloop_total_enter_ms_ = 0;
  bool slow_lock_warned_ = false;
};

const char* driveStateName(DriveState s);
float clampValue(float v, float lo, float hi);
float wrapAnglePi(float rad);

// Enforces both the 12 V 6 A constant-power DC bus ceiling and VIN sag foldback.
float computeEffectiveCurrentLimit(float requested_limit_a, float v_dq_mag_v, float vin_v,
                                   float max_bus_current_a,
                                   const sl_cfg::PowerProfile& profile = sl_cfg::kProfileBench12V6A);

// Projects pre-handoff I/f current onto the rotor q-axis (I_ol * cos(phase_err)) for bumpless closed-loop entry.
float computeHandoffCurrentFf(float openloop_current_a, float phase_err_rad, float cmd_motor_rad_s,
                              float current_limit_a);

}  // namespace sl_ctrl

#endif  // SL_STATE_MACHINE_H
