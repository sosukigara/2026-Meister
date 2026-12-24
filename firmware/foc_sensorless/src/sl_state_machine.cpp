#include "sl_state_machine.h"

#include <cmath>

#include "sl_config.h"
#include "sl_control_math.h"

namespace sl_ctrl {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kCmdZeroEpsRadS = 0.5f;

bool sameSign(float a, float b) {
  return (a > 0.0f && b > 0.0f) || (a < 0.0f && b < 0.0f);
}

// Decelerate more gently than accelerating to avoid regenerative OVP spikes on a 12 V 6 A bench supply.
float slewAsymmetric(float current, float target, float accel_rate, float decel_rate, float dt_s) {
  const bool decelerating =
      (std::fabs(target) < std::fabs(current)) || (current != 0.0f && !sameSign(current, target));
  const float rate = decelerating ? decel_rate : accel_rate;
  const float max_delta = rate * dt_s;
  const float diff = target - current;
  if (diff > max_delta) return current + max_delta;
  if (diff < -max_delta) return current - max_delta;
  return target;
}

}  // namespace

float clampValue(float v, float lo, float hi) {
  if (lo > hi) return lo;
  if (!std::isfinite(v)) {
    if (0.0f < lo) return lo;
    if (0.0f > hi) return hi;
    return 0.0f;
  }
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float wrapAnglePi(float rad) {
  if (!std::isfinite(rad)) return 0.0f;
  float a = std::fmod(rad + kPi, kTwoPi);
  if (a < 0.0f) a += kTwoPi;
  return a - kPi;
}

float computeEffectiveCurrentLimit(float requested_limit_a, float v_dq_mag_v, float vin_v,
                                   float max_bus_current_a, const sl_cfg::PowerProfile& profile) {
  const float req = clampValue(requested_limit_a, 0.0f, sl_cfg::kCurrentLimitMaxA);
  const float v_bus = clampValue(vin_v, profile.vin_uvlo_trip_v, 16.0f);
  const float v_eff = !std::isfinite(v_dq_mag_v)
                          ? sl_cfg::kVoltageLimitMaxV
                          : (std::fabs(v_dq_mag_v) > sl_cfg::kBusVoltageFloorV ? std::fabs(v_dq_mag_v)
                                                                              : sl_cfg::kBusVoltageFloorV);
  const float bus_cap = clampValue(max_bus_current_a, sl_cfg::kMaxBusCurrentMinA, sl_cfg::kMaxBusCurrentMaxA);

  // Constant-power phase current ceiling: keeps DC bus draw below bus_cap at high speed while allowing full torque at low speed.
  const float power_phase_cap = (v_bus * bus_cap) / (v_eff * sl_cfg::kBusPowerMarginFactor);
  float limited = req < power_phase_cap ? req : power_phase_cap;

  // VIN sag foldback: derate linearly before reaching the profile's UVLO threshold.
  float vin_scale = 1.0f;
  if (!std::isfinite(vin_v)) {
    vin_scale = profile.vin_foldback_min_scale;
  } else if (vin_v < profile.vin_foldback_start_v) {
    const float span = profile.vin_foldback_start_v - profile.vin_foldback_full_v;
    const float frac = span > 1e-6f
                           ? clampValue((vin_v - profile.vin_foldback_full_v) / span, 0.0f, 1.0f)
                           : 0.0f;
    vin_scale = profile.vin_foldback_min_scale +
                (1.0f - profile.vin_foldback_min_scale) * frac;
  }
  limited *= vin_scale;
  const float floor_a =
      (req < sl_cfg::kCurrentLimitMinA * 0.5f) ? req : (sl_cfg::kCurrentLimitMinA * 0.5f);
  return clampValue(limited, floor_a, req);
}

float computeHandoffCurrentFf(float openloop_current_a, float phase_err_rad, float cmd_motor_rad_s,
                              float current_limit_a) {
  if (!std::isfinite(openloop_current_a) || !std::isfinite(phase_err_rad) ||
      !std::isfinite(cmd_motor_rad_s) || !std::isfinite(current_limit_a) || current_limit_a <= 0.0f) {
    return 0.0f;
  }
  // Open-loop stator field sits at theta_ol + pi/2 while rotor flux is at theta_ol + phase_err;
  // q-axis torque projection is I_ol * sin(pi/2 - phase_err) = I_ol * cos(phase_err).
  const float iq_est = openloop_current_a * std::cos(wrapAnglePi(phase_err_rad));
  const float cap = current_limit_a * sl_cfg::kHandoffCurrentFfMaxRatio;
  if (cmd_motor_rad_s > 0.0f) return clampValue(iq_est, 0.0f, cap);
  if (cmd_motor_rad_s < 0.0f) return clampValue(iq_est, -cap, 0.0f);
  return 0.0f;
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
  phase_err_lpf_ = 0.0f;
  has_phase_lpf_ = false;
  fallback_low_active_ = false;
  fallback_low_since_ms_ = 0;
  desync_active_ = false;
  desync_since_ms_ = 0;
  outer_integrator_ = 0.0f;
  stall_active_ = false;
  stall_since_ms_ = 0;
  resync_count_ = 0;
  clean_run_active_ = false;
  clean_run_since_ms_ = 0;
  last_cmd_sign_ = 0;
  reversal_grace_active_ = false;
  reversal_since_ms_ = 0;
  openloop_total_enter_ms_ = 0;
  slow_lock_warned_ = false;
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
    has_phase_lpf_ = false;
    fallback_low_active_ = false;
    desync_active_ = false;
    outer_integrator_ = 0.0f;
    stall_active_ = false;
    clean_run_active_ = false;
  }
  if (next == DriveState::OPENLOOP_RAMP) {
    obs_stable_ = false;
    has_phase_lpf_ = false;
    fallback_low_active_ = false;
    desync_active_ = false;
    stall_active_ = false;
    openloop_total_enter_ms_ = now_ms;
    slow_lock_warned_ = false;
  }
  if (next == DriveState::CLOSEDLOOP_OBSERVER) {
    fallback_low_active_ = false;
    desync_active_ = false;
    stall_active_ = false;
  }
}

float DriveStateMachine::computeOuterTrim(const StateInput& in, float dt_s) {
  if (!in.outer_loop_enabled || !in.as5600_ok || !std::isfinite(in.cmd_motor_rad_s) ||
      !std::isfinite(in.wheel_meas_rad_s)) {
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

float DriveStateMachine::computeDynamicOpenLoopCurrent(const StateInput& in) const {
  return computeAdaptiveIfCurrent(in.cmd_motor_rad_s, in.wheel_meas_rad_s, in.outer_loop_enabled,
                                  in.as5600_ok, in.active_power_w, in.flux_linkage_wb,
                                  in.pole_pairs, sl_cfg::kOpenLoopCurrentIdleA,
                                  in.openloop_current_max_a);
}

bool DriveStateMachine::checkPhaseSynced(const StateInput& in) {
  if (!in.phase_valid || !std::isfinite(in.phase_err_rad)) {
    has_phase_lpf_ = false;
    return false;
  }
  const float err = wrapAnglePi(in.phase_err_rad);
  if (!has_phase_lpf_) {
    phase_err_lpf_ = err;
    has_phase_lpf_ = true;
    return false;
  }
  const float delta = wrapAnglePi(err - phase_err_lpf_);
  phase_err_lpf_ = wrapAnglePi(phase_err_lpf_ + sl_cfg::kPhaseFilterAlpha * delta);

  const bool fwd = in.cmd_motor_rad_s >= 0.0f;
  const bool in_band = fwd ? (err >= sl_cfg::kPhaseFwdMinRad && err <= sl_cfg::kPhaseFwdMaxRad)
                           : (err >= sl_cfg::kPhaseRevMinRad && err <= sl_cfg::kPhaseRevMaxRad);
  const bool jitter_ok = std::fabs(delta) <= sl_cfg::kPhaseJitterMaxRad;
  return in_band && jitter_ok;
}

bool DriveStateMachine::checkStall(const StateInput& in) {
  if (!in.outer_loop_enabled || !in.as5600_ok) {
    stall_active_ = false;
    return false;
  }
  if (reversal_grace_active_) {
    if (static_cast<uint32_t>(in.now_ms - reversal_since_ms_) < sl_cfg::kReversalGraceMs) {
      stall_active_ = false;
      return false;
    }
    reversal_grace_active_ = false;
  }
  const float cmd_wheel = in.cmd_motor_rad_s / sl_cfg::kGearRatio;
  if (std::fabs(cmd_wheel) < sl_cfg::kStallCmdMinWheelRadS) {
    stall_active_ = false;
    return false;
  }
  const bool non_finite_wheel = !std::isfinite(in.wheel_meas_rad_s);
  const float err = non_finite_wheel ? 0.0f : std::fabs(cmd_wheel - in.wheel_meas_rad_s);
  const bool wrong_dir = !non_finite_wheel && std::fabs(in.wheel_meas_rad_s) > 0.10f &&
                         !sameSign(cmd_wheel, in.wheel_meas_rad_s);
  if (non_finite_wheel || err > sl_cfg::kStallErrWheelRadS || wrong_dir) {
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
    dt_s = (dt_ms > 0x80000000u) ? 0.001f
                                 : clampValue(static_cast<float>(dt_ms) * 1e-3f, 0.001f, 0.2f);
  }
  last_step_ms_ = in.now_ms;
  has_last_step_ = true;

  if (state_ == DriveState::FAULT) {
    out.state = state_;
    out.fault = fault_;
    out.resync_count = resync_count_;
    return out;
  }

  const float max_motor_rad_s = sl_cfg::kMaxMotorRps * kTwoPi;
  const float cmd = clampValue(in.cmd_motor_rad_s, -max_motor_rad_s, max_motor_rad_s);
  const bool cmd_active = std::fabs(cmd) >= kCmdZeroEpsRadS;

  if (!cmd_active) {
    resync_count_ = 0;
    last_cmd_sign_ = 0;
    enterState(DriveState::IDLE, in.now_ms, out);
    out.state = state_;
    return out;
  }

  const int8_t cmd_sign = cmd > 0.0f ? 1 : -1;
  if (last_cmd_sign_ != 0 && cmd_sign != last_cmd_sign_) {
    reversal_grace_active_ = true;
    reversal_since_ms_ = in.now_ms;
    stall_active_ = false;
  }
  last_cmd_sign_ = cmd_sign;

  // Plan B: velocity_openloop with accel/decel slew-rate, AS5600 outer PI trim, dynamic I/f current, and stall resync.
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
      ramp_vel_rad_s_ = 0.0f;
      outer_integrator_ = 0.0f;
      clean_run_active_ = false;
      out.resync_triggered = true;
    } else if (resync_count_ > 0 && !stall_active_) {
      if (!clean_run_active_) {
        clean_run_active_ = true;
        clean_run_since_ms_ = in.now_ms;
      } else if (static_cast<uint32_t>(in.now_ms - clean_run_since_ms_) >=
                 sl_cfg::kResyncClearCleanMs) {
        resync_count_ = 0;
        clean_run_active_ = false;
      }
    } else {
      clean_run_active_ = false;
    }
    // Plan B synchronous I/f: hold commanded frequency (with slip-prevention slowback under heavy lag)
    // and rely on dynamic I/f current boost rather than outer PI speed-up.
    outer_integrator_ = 0.0f;
    const float trim = 0.0f;
    const float slip_scale = computeIfSlipSlowbackScale(
        cmd, in.wheel_meas_rad_s, in.outer_loop_enabled, in.as5600_ok);
    const float desired = clampValue(cmd * slip_scale, -max_motor_rad_s, max_motor_rad_s);
    ramp_vel_rad_s_ = slewAsymmetric(ramp_vel_rad_s_, desired, sl_cfg::kStartupAccelRadS2,
                                     sl_cfg::kDecelSlewRadS2, dt_s);
    out.state = state_;
    out.motor_enabled = true;
    out.closed_loop = false;
    out.motor_target_rad_s = ramp_vel_rad_s_;
    out.openloop_current_a = computeDynamicOpenLoopCurrent(in);
    out.outer_trim_rad_s = trim;
    out.resync_count = resync_count_;
    return out;
  }

  // Hybrid Observer Mode: ALIGN_LOCK -> OPENLOOP_RAMP (low-speed I/f) <-> CLOSEDLOOP_OBSERVER.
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
      out.openloop_current_a = clampValue(in.openloop_current_max_a, sl_cfg::kOpenLoopCurrentMinA,
                                          sl_cfg::kOpenLoopCurrentMaxA);
      out.resync_count = resync_count_;
      return out;
    }
  }

  if (state_ == DriveState::OPENLOOP_RAMP) {
    const bool allow_closed_loop = std::fabs(cmd) >= sl_cfg::kClosedLoopMinRadS;
    const float dir = cmd >= 0.0f ? 1.0f : -1.0f;
    float trim = 0.0f;

    if (!allow_closed_loop) {
      // Low-speed I/f steady mode: apply AS5600 outer PI trim, dynamic I/f current, and stall guard.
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
        out.openloop_current_a = clampValue(in.openloop_current_max_a, sl_cfg::kOpenLoopCurrentMinA,
                                            sl_cfg::kOpenLoopCurrentMaxA);
        out.resync_count = resync_count_;
        return out;
      }
      // Low-speed I/f steady mode: boost current via AS5600 lag, but do not push synchronous frequency up
      // with outer PI trim (increasing I/f frequency under load accelerates synchronous pull-out).
      if (resync_count_ > 0 && !stall_active_) {
        if (!clean_run_active_) {
          clean_run_active_ = true;
          clean_run_since_ms_ = in.now_ms;
        } else if (static_cast<uint32_t>(in.now_ms - clean_run_since_ms_) >=
                   sl_cfg::kResyncClearCleanMs) {
          resync_count_ = 0;
          clean_run_active_ = false;
        }
      } else {
        clean_run_active_ = false;
      }
      outer_integrator_ = 0.0f;
      trim = 0.0f;
      const float slip_scale = computeIfSlipSlowbackScale(
          cmd, in.wheel_meas_rad_s, in.outer_loop_enabled, in.as5600_ok);
      const float low_goal =
          clampValue(cmd * slip_scale, -sl_cfg::kHandoffMotorRadS, sl_cfg::kHandoffMotorRadS);
      ramp_vel_rad_s_ = slewAsymmetric(ramp_vel_rad_s_, low_goal, sl_cfg::kStartupAccelRadS2,
                                       sl_cfg::kDecelSlewRadS2, dt_s);
      obs_stable_ = false;
      has_phase_lpf_ = false;
      state_enter_ms_ = in.now_ms;
      openloop_total_enter_ms_ = in.now_ms;
      slow_lock_warned_ = false;
    } else {
      const float ramp_goal = std::fabs(cmd) >= sl_cfg::kHandoffMotorRadS
                                  ? cmd
                                  : (dir * sl_cfg::kHandoffMotorRadS);
      ramp_vel_rad_s_ = slewAsymmetric(ramp_vel_rad_s_, ramp_goal, sl_cfg::kStartupAccelRadS2,
                                       sl_cfg::kDecelSlewRadS2, dt_s);

      const bool obs_vel_ok = std::fabs(in.observer_rad_s) >= sl_cfg::kHandoffObsStableRadS &&
                              sameSign(in.observer_rad_s, cmd);
      const bool wheel_vel_ok = !in.outer_loop_enabled || !in.as5600_ok ||
                                (std::fabs(in.wheel_meas_rad_s) >= sl_cfg::kHandoffWheelMinRadS &&
                                 sameSign(in.wheel_meas_rad_s, cmd));
      const float vel_tol = std::fabs(cmd) * sl_cfg::kHandoffVelMatchRatio > sl_cfg::kHandoffVelMatchMinRadS
                                ? (std::fabs(cmd) * sl_cfg::kHandoffVelMatchRatio)
                                : sl_cfg::kHandoffVelMatchMinRadS;
      const bool vel_match_ok =
          !in.outer_loop_enabled || !in.as5600_ok ||
          (std::isfinite(in.wheel_meas_rad_s) &&
           std::fabs(in.observer_rad_s - in.wheel_meas_rad_s * sl_cfg::kGearRatio) <= vel_tol);
      const bool flux_ok = std::isfinite(in.flux_norm_ratio) &&
                           in.flux_norm_ratio >= sl_cfg::kHandoffFluxMinRatio &&
                           in.flux_norm_ratio <= sl_cfg::kHandoffFluxMaxRatio;
      const bool phase_ok = checkPhaseSynced(in);

      if (obs_vel_ok && wheel_vel_ok && vel_match_ok && flux_ok && phase_ok) {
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

      const bool climbing_progress = in.outer_loop_enabled && in.as5600_ok &&
                                     sameSign(in.wheel_meas_rad_s, cmd) &&
                                     std::fabs(in.wheel_meas_rad_s) >= sl_cfg::kClimbingProgressWheelRadS;
      const uint32_t openloop_total_ms =
          static_cast<uint32_t>(in.now_ms - openloop_total_enter_ms_);
      const bool hard_openloop_expired =
          openloop_total_ms >= (sl_cfg::kMaxClimbingOpenLoopMs * 2u);
      if (climbing_progress && !hard_openloop_expired) {
        state_enter_ms_ = in.now_ms;
        if (!slow_lock_warned_ && openloop_total_ms >= sl_cfg::kMaxClimbingOpenLoopMs) {
          slow_lock_warned_ = true;
          out.observer_lock_slow = true;
        }
      }

      if (state_ == DriveState::OPENLOOP_RAMP &&
          (hard_openloop_expired ||
           static_cast<uint32_t>(in.now_ms - state_enter_ms_) >= sl_cfg::kStartupTimeoutMs)) {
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
        out.openloop_current_a = clampValue(in.openloop_current_max_a, sl_cfg::kOpenLoopCurrentMinA,
                                            sl_cfg::kOpenLoopCurrentMaxA);
        out.resync_count = resync_count_;
        return out;
      }
    }

    if (state_ == DriveState::OPENLOOP_RAMP) {
      out.state = state_;
      out.motor_enabled = true;
      out.closed_loop = false;
      out.motor_target_rad_s = ramp_vel_rad_s_;
      out.openloop_current_a = computeDynamicOpenLoopCurrent(in);
      out.outer_trim_rad_s = trim;
      out.resync_count = resync_count_;
      return out;
    }
  }

  // CLOSEDLOOP_OBSERVER
  const bool grace_expired =
      static_cast<uint32_t>(in.now_ms - state_enter_ms_) >= sl_cfg::kHandoffGraceMs;

  // Immediate smooth fallback on low command or direction reversal.
  if (std::fabs(cmd) < sl_cfg::kClosedLoopMinRadS ||
      (grace_expired && !sameSign(in.observer_rad_s, cmd))) {
    ramp_vel_rad_s_ = clampValue(in.observer_rad_s, -max_motor_rad_s, max_motor_rad_s);
    enterState(DriveState::OPENLOOP_RAMP, in.now_ms, out);
    out.state = state_;
    out.motor_enabled = true;
    out.closed_loop = false;
    out.motor_target_rad_s = ramp_vel_rad_s_;
    out.openloop_current_a = computeDynamicOpenLoopCurrent(in);
    out.soft_fallback_triggered = true;
    out.resync_count = resync_count_;
    return out;
  }

  // Hysteresis soft fallback when heavy load pulls wheel speed below the reliable observer floor.
  if (grace_expired && in.outer_loop_enabled && in.as5600_ok &&
      (!std::isfinite(in.wheel_meas_rad_s) ||
       std::fabs(in.wheel_meas_rad_s) < sl_cfg::kFallbackWheelMinRadS)) {
    if (!fallback_low_active_) {
      fallback_low_active_ = true;
      fallback_low_since_ms_ = in.now_ms;
    } else if (static_cast<uint32_t>(in.now_ms - fallback_low_since_ms_) >=
               sl_cfg::kFallbackHoldMs) {
      ramp_vel_rad_s_ = clampValue(in.wheel_meas_rad_s * sl_cfg::kGearRatio,
                                   -max_motor_rad_s, max_motor_rad_s);
      enterState(DriveState::OPENLOOP_RAMP, in.now_ms, out);
      out.state = state_;
      out.motor_enabled = true;
      out.closed_loop = false;
      out.motor_target_rad_s = ramp_vel_rad_s_;
      out.openloop_current_a = computeDynamicOpenLoopCurrent(in);
      out.soft_fallback_triggered = true;
      out.resync_count = resync_count_;
      return out;
    }
  } else {
    fallback_low_active_ = false;
  }

  // Pre-emptive desync guard: bail out to I/f before observer loss drives |id| into OC_HARD (3.15 A).
  if (grace_expired) {
    const bool id_bad = !std::isfinite(in.id_meas_a) || std::fabs(in.id_meas_a) > sl_cfg::kDesyncIdMaxA;
    const bool vel_diverge =
        in.outer_loop_enabled && in.as5600_ok && std::isfinite(in.wheel_meas_rad_s) &&
        std::fabs(in.observer_rad_s - in.wheel_meas_rad_s * sl_cfg::kGearRatio) >
            sl_cfg::kDesyncVelErrRadS;
    if (id_bad || vel_diverge) {
      if (!desync_active_) {
        desync_active_ = true;
        desync_since_ms_ = in.now_ms;
      } else if (static_cast<uint32_t>(in.now_ms - desync_since_ms_) >= sl_cfg::kDesyncDetectMs) {
        if (++resync_count_ > sl_cfg::kMaxResyncAttempts) {
          fault_ = FaultReason::STALL_MAX_RESYNC;
          enterState(DriveState::FAULT, in.now_ms, out);
          out.state = state_;
          out.fault = fault_;
          out.motor_enabled = false;
          out.closed_loop = false;
          out.motor_target_rad_s = 0.0f;
          out.desync_fallback_triggered = true;
          out.resync_count = resync_count_;
          return out;
        }
        const float safe_vel = (in.outer_loop_enabled && in.as5600_ok &&
                                std::isfinite(in.wheel_meas_rad_s))
                                   ? (in.wheel_meas_rad_s * sl_cfg::kGearRatio)
                                   : in.observer_rad_s;
        ramp_vel_rad_s_ = clampValue(safe_vel, -max_motor_rad_s, max_motor_rad_s);
        enterState(DriveState::OPENLOOP_RAMP, in.now_ms, out);
        out.state = state_;
        out.motor_enabled = true;
        out.closed_loop = false;
        out.motor_target_rad_s = ramp_vel_rad_s_;
        out.openloop_current_a = computeDynamicOpenLoopCurrent(in);
        out.soft_fallback_triggered = true;
        out.desync_fallback_triggered = true;
        out.resync_count = resync_count_;
        return out;
      }
    } else {
      desync_active_ = false;
    }
  } else {
    desync_active_ = false;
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
    out.openloop_current_a = clampValue(in.openloop_current_max_a, sl_cfg::kOpenLoopCurrentMinA,
                                        sl_cfg::kOpenLoopCurrentMaxA);
    out.resync_count = resync_count_;
    return out;
  }

  if (resync_count_ > 0 && !stall_active_ && !fallback_low_active_ && !desync_active_) {
    if (!clean_run_active_) {
      clean_run_active_ = true;
      clean_run_since_ms_ = in.now_ms;
    } else if (static_cast<uint32_t>(in.now_ms - clean_run_since_ms_) >=
               sl_cfg::kResyncClearCleanMs) {
      resync_count_ = 0;
      clean_run_active_ = false;
    }
  } else {
    clean_run_active_ = false;
  }

  // Closed-loop velocity tracking is handled by the unified DualFeedbackSpeedController in SlDrive
  // (P on observer velocity, I on AS5600 wheel velocity), so pass the clean commanded target here.
  outer_integrator_ = 0.0f;
  out.state = state_;
  out.motor_enabled = true;
  out.closed_loop = true;
  out.motor_target_rad_s = cmd;
  out.outer_trim_rad_s = 0.0f;
  out.resync_count = resync_count_;
  return out;
}

}  // namespace sl_ctrl
