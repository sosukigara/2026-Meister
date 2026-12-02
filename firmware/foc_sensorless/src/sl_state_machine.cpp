#include "sl_state_machine.h"

#include <cmath>

#include "sl_config.h"

namespace sl_ctrl {

namespace {

constexpr float kCmdZeroEpsRadS = 0.5f;

bool sameSign(float a, float b) {
  return (a > 0.0f && b > 0.0f) || (a < 0.0f && b < 0.0f);
}

float slewToward(float current, float target, float max_rate, float dt_s) {
  const float max_delta = max_rate * dt_s;
  const float diff = target - current;
  if (diff > max_delta) return current + max_delta;
  if (diff < -max_delta) return current - max_delta;
  return target;
}

}  // namespace

float clampValue(float v, float lo, float hi) {
  if (!std::isfinite(v)) return lo;
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

const char* driveStateName(DriveState s) {
  switch (s) {
    case DriveState::IDLE:
      return "IDLE";
    case DriveState::ALIGN_LOCK:
      return "ALIGN_LOCK";
    case DriveState::OPENLOOP_RAMP:
      return "OPENLOOP_RAMP";
    case DriveState::CLOSEDLOOP_OBSERVER:
      return "CLOSEDLOOP_OBS";
    case DriveState::OPENLOOP_GUIDED:
      return "OPENLOOP_PLANB";
    case DriveState::FAULT:
      return "FAULT";
  }
  return "UNKNOWN";
}

void DriveStateMachine::reset() {
  state_ = DriveState::IDLE;
  fault_ = FaultReason::NONE;
  state_enter_ms_ = 0;
  has_last_step_ = false;
  ramp_vel_rad_s_ = 0.0f;
  obs_stable_ = false;
  obs_stable_since_ms_ = 0;
  outer_integrator_ = 0.0f;
  stall_active_ = false;
  stall_since_ms_ = 0;
  resync_count_ = 0;
}

void DriveStateMachine::latchExternalFault() {
  state_ = DriveState::FAULT;
  fault_ = FaultReason::EXTERNAL_FAULT;
  ramp_vel_rad_s_ = 0.0f;
  outer_integrator_ = 0.0f;
}

void DriveStateMachine::clearFault() {
  if (state_ == DriveState::FAULT) {
    reset();
  }
}

void DriveStateMachine::enterState(DriveState next, uint32_t now_ms, StateOutput& out) {
  if (state_ == next) return;
  state_ = next;
  state_enter_ms_ = now_ms;
  out.state_changed = true;
  if (next == DriveState::IDLE || next == DriveState::ALIGN_LOCK || next == DriveState::FAULT) {
    ramp_vel_rad_s_ = 0.0f;
    obs_stable_ = false;
    outer_integrator_ = 0.0f;
    stall_active_ = false;
  }
  if (next == DriveState::OPENLOOP_RAMP) {
    obs_stable_ = false;
    stall_active_ = false;
  }
}

float DriveStateMachine::computeOuterTrim(const StateInput& in, float dt_s) {
  if (!in.outer_loop_enabled || !in.as5600_ok) {
    outer_integrator_ = 0.0f;
    return 0.0f;
  }
  const float cmd_wheel_rad_s = in.cmd_motor_rad_s / sl_cfg::kGearRatio;
  const float err_wheel = cmd_wheel_rad_s - in.wheel_meas_rad_s;
  outer_integrator_ = clampValue(
      outer_integrator_ + err_wheel * sl_cfg::kOuterVelI * dt_s,
      -sl_cfg::kOuterTrimMaxMotorRadS, sl_cfg::kOuterTrimMaxMotorRadS);
  const float trim = err_wheel * sl_cfg::kOuterVelP + outer_integrator_;
  return clampValue(trim, -sl_cfg::kOuterTrimMaxMotorRadS, sl_cfg::kOuterTrimMaxMotorRadS);
}

bool DriveStateMachine::checkStall(const StateInput& in) {
  if (!in.outer_loop_enabled || !in.as5600_ok) {
    stall_active_ = false;
    return false;
  }
  const float cmd_wheel = in.cmd_motor_rad_s / sl_cfg::kGearRatio;
  if (std::fabs(cmd_wheel) < sl_cfg::kStallCmdMinWheelRadS) {
    stall_active_ = false;
    return false;
  }
  const float err = std::fabs(cmd_wheel - in.wheel_meas_rad_s);
  const bool wrong_dir =
      std::fabs(in.wheel_meas_rad_s) > 0.10f && !sameSign(cmd_wheel, in.wheel_meas_rad_s);
  if (err > sl_cfg::kStallErrWheelRadS || wrong_dir) {
    if (!stall_active_) {
      stall_active_ = true;
      stall_since_ms_ = in.now_ms;
    } else if (static_cast<uint32_t>(in.now_ms - stall_since_ms_) >= sl_cfg::kStallDetectMs) {
      stall_active_ = false;
      return true;
    }
  } else {
    stall_active_ = false;
  }
  return false;
}

StateOutput DriveStateMachine::step(const StateInput& in) {
  StateOutput out;
  float dt_s = 0.02f;
  if (has_last_step_) {
    const uint32_t dt_ms = static_cast<uint32_t>(in.now_ms - last_step_ms_);
    dt_s = clampValue(static_cast<float>(dt_ms) * 1e-3f, 0.001f, 0.2f);
  }
  last_step_ms_ = in.now_ms;
  has_last_step_ = true;

  if (state_ == DriveState::FAULT) {
    out.state = state_;
    out.fault = fault_;
    out.resync_count = resync_count_;
    return out;
  }

  const float max_motor_rad_s = sl_cfg::kMaxMotorRps * 6.2831853f;
  const float cmd = clampValue(in.cmd_motor_rad_s, -max_motor_rad_s, max_motor_rad_s);
  const bool cmd_active = std::fabs(cmd) >= kCmdZeroEpsRadS;

  if (!cmd_active) {
    resync_count_ = 0;
    enterState(DriveState::IDLE, in.now_ms, out);
    out.state = state_;
    return out;
  }

  // Plan B: velocity_openloop with accel slew-rate, AS5600 outer PI trim, and stall resync.
  if (!in.use_observer) {
    if (state_ == DriveState::IDLE) {
      enterState(DriveState::OPENLOOP_GUIDED, in.now_ms, out);
    }
    if (checkStall(in)) {
      if (++resync_count_ > sl_cfg::kMaxResyncAttempts) {
        fault_ = FaultReason::STALL_MAX_RESYNC;
        enterState(DriveState::FAULT, in.now_ms, out);
        out.state = state_;
        out.fault = fault_;
        out.resync_count = resync_count_;
        return out;
      }
      // Drop ramp back to 0 and briefly re-lock before re-accelerating.
      ramp_vel_rad_s_ = 0.0f;
      outer_integrator_ = 0.0f;
      out.resync_triggered = true;
    }
    const float trim = computeOuterTrim(in, dt_s);
    const float desired = clampValue(cmd + trim, -max_motor_rad_s, max_motor_rad_s);
    ramp_vel_rad_s_ = slewToward(ramp_vel_rad_s_, desired, sl_cfg::kStartupAccelRadS2, dt_s);
    out.state = state_;
    out.motor_enabled = true;
    out.closed_loop = false;
    out.motor_target_rad_s = ramp_vel_rad_s_;
    out.outer_trim_rad_s = trim;
    out.resync_count = resync_count_;
    return out;
  }

  // Plan A: ALIGN_LOCK -> OPENLOOP_RAMP -> CLOSEDLOOP_OBSERVER.
  if (state_ == DriveState::IDLE) {
    enterState(DriveState::ALIGN_LOCK, in.now_ms, out);
  }

  if (state_ == DriveState::ALIGN_LOCK) {
    if (static_cast<uint32_t>(in.now_ms - state_enter_ms_) >= sl_cfg::kAlignLockMs) {
      enterState(DriveState::OPENLOOP_RAMP, in.now_ms, out);
    } else {
      out.state = state_;
      out.motor_enabled = true;
      out.closed_loop = false;
      out.motor_target_rad_s = 0.0f;
      out.resync_count = resync_count_;
      return out;
    }
  }

  if (state_ == DriveState::OPENLOOP_RAMP) {
    const bool allow_closed_loop = std::fabs(cmd) >= sl_cfg::kClosedLoopMinRadS;
    const float dir = cmd >= 0.0f ? 1.0f : -1.0f;
    // Below kClosedLoopMinRadS BEMF is too weak for sensorless closed loop; hold commanded speed in open loop.
    const float ramp_goal = !allow_closed_loop
                                ? cmd
                                : (std::fabs(cmd) >= sl_cfg::kHandoffMotorRadS
                                       ? cmd
                                       : (dir * sl_cfg::kHandoffMotorRadS));
    ramp_vel_rad_s_ = slewToward(ramp_vel_rad_s_, ramp_goal, sl_cfg::kStartupAccelRadS2, dt_s);

    if (!allow_closed_loop) {
      obs_stable_ = false;
      // Start timeout window only once command rises into the closed-loop speed range.
      state_enter_ms_ = in.now_ms;
    } else {
      const bool obs_ok = std::fabs(in.observer_rad_s) >= sl_cfg::kHandoffObsStableRadS &&
                          sameSign(in.observer_rad_s, cmd);
      if (obs_ok) {
        if (!obs_stable_) {
          obs_stable_ = true;
          obs_stable_since_ms_ = in.now_ms;
        } else if (static_cast<uint32_t>(in.now_ms - obs_stable_since_ms_) >=
                   sl_cfg::kHandoffHoldMs) {
          enterState(DriveState::CLOSEDLOOP_OBSERVER, in.now_ms, out);
        }
      } else {
        obs_stable_ = false;
      }

      if (state_ == DriveState::OPENLOOP_RAMP &&
          static_cast<uint32_t>(in.now_ms - state_enter_ms_) >= sl_cfg::kStartupTimeoutMs) {
        if (++resync_count_ > sl_cfg::kMaxResyncAttempts) {
          fault_ = FaultReason::STARTUP_TIMEOUT;
          enterState(DriveState::FAULT, in.now_ms, out);
          out.state = state_;
          out.fault = fault_;
          out.resync_count = resync_count_;
          return out;
        }
        out.resync_triggered = true;
        enterState(DriveState::ALIGN_LOCK, in.now_ms, out);
        out.state = state_;
        out.motor_enabled = true;
        out.closed_loop = false;
        out.motor_target_rad_s = 0.0f;
        out.resync_count = resync_count_;
        return out;
      }
    }

    if (state_ == DriveState::OPENLOOP_RAMP) {
      out.state = state_;
      out.motor_enabled = true;
      out.closed_loop = false;
      out.motor_target_rad_s = ramp_vel_rad_s_;
      out.resync_count = resync_count_;
      return out;
    }
  }

  // CLOSEDLOOP_OBSERVER
  const bool grace_expired =
      static_cast<uint32_t>(in.now_ms - state_enter_ms_) >= sl_cfg::kHandoffGraceMs;
  if (std::fabs(cmd) < sl_cfg::kClosedLoopMinRadS ||
      (grace_expired && !sameSign(in.observer_rad_s, cmd))) {
    // Seed ramp velocity from current observer speed so forward<->reverse deceleration is continuous.
    ramp_vel_rad_s_ = clampValue(in.observer_rad_s, -max_motor_rad_s, max_motor_rad_s);
    enterState(DriveState::OPENLOOP_RAMP, in.now_ms, out);
    out.state = state_;
    out.motor_enabled = true;
    out.closed_loop = false;
    out.motor_target_rad_s = ramp_vel_rad_s_;
    out.resync_count = resync_count_;
    return out;
  }

  if (checkStall(in)) {
    if (++resync_count_ > sl_cfg::kMaxResyncAttempts) {
      fault_ = FaultReason::STALL_MAX_RESYNC;
      enterState(DriveState::FAULT, in.now_ms, out);
      out.state = state_;
      out.fault = fault_;
      out.resync_count = resync_count_;
      return out;
    }
    out.resync_triggered = true;
    enterState(DriveState::ALIGN_LOCK, in.now_ms, out);
    out.state = state_;
    out.motor_enabled = true;
    out.closed_loop = false;
    out.motor_target_rad_s = 0.0f;
    out.resync_count = resync_count_;
    return out;
  }

  const float trim = computeOuterTrim(in, dt_s);
  const float desired = clampValue(cmd + trim, -max_motor_rad_s, max_motor_rad_s);
  out.state = state_;
  out.motor_enabled = true;
  out.closed_loop = true;
  out.motor_target_rad_s = desired;
  out.outer_trim_rad_s = trim;
  out.resync_count = resync_count_;
  return out;
}

}  // namespace sl_ctrl
