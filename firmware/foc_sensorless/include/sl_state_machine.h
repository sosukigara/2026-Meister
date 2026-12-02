#ifndef SL_STATE_MACHINE_H
#define SL_STATE_MACHINE_H

#include <cstdint>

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
  bool outer_loop_enabled = false;  // Step 3: false (bare motor), Step 4: true (AS5600 integrated)
  bool as5600_ok = false;
  bool use_observer = true;         // true = Plan A, false = Plan B
};

struct StateOutput {
  DriveState state = DriveState::IDLE;
  FaultReason fault = FaultReason::NONE;
  bool motor_enabled = false;
  bool closed_loop = false;         // true -> foc_current velocity, false -> velocity_openloop
  float motor_target_rad_s = 0.0f;  // Target fed to motor.move()
  float outer_trim_rad_s = 0.0f;
  uint8_t resync_count = 0;
  bool state_changed = false;
  bool resync_triggered = false;
};

// Pure C++ state machine for sensorless startup, observer handoff, outer AS5600 PI, and stall resync.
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
  bool checkStall(const StateInput& in);

  DriveState state_ = DriveState::IDLE;
  FaultReason fault_ = FaultReason::NONE;
  uint32_t state_enter_ms_ = 0;
  uint32_t last_step_ms_ = 0;
  bool has_last_step_ = false;

  float ramp_vel_rad_s_ = 0.0f;
  uint32_t obs_stable_since_ms_ = 0;
  bool obs_stable_ = false;

  float outer_integrator_ = 0.0f;
  bool stall_active_ = false;
  uint32_t stall_since_ms_ = 0;
  uint8_t resync_count_ = 0;
};

const char* driveStateName(DriveState s);
float clampValue(float v, float lo, float hi);

}  // namespace sl_ctrl

#endif  // SL_STATE_MACHINE_H
