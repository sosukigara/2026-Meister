#include <unity.h>

#include <cmath>

#include "sl_config.h"
#include "sl_control_math.h"
#include "sl_encoder_guard.h"
#include "sl_fault_map.h"
#include "sl_observer.h"
#include "sl_power_profile.h"
#include "sl_protocol.h"
#include "sl_safety_math.h"
#include "sl_state_machine.h"

using sl_ctrl::DriveState;
using sl_ctrl::DriveStateMachine;
using sl_ctrl::FaultReason;
using sl_ctrl::StateInput;
using sl_ctrl::StateOutput;

namespace {

StateOutput driveToClosedLoop(DriveStateMachine& sm, StateInput& in) {
  in.now_ms = 0;
  sm.step(in);
  in.now_ms = sl_cfg::kAlignLockMs;
  sm.step(in);
  // First step seeds phase_err_lpf_, second starts obs_stable_ timer, then hold for kHandoffHoldMs.
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kHandoffHoldMs;
  return sm.step(in);
}

}  // namespace

void test_plan_a_startup_handoff_to_closed_loop() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.cmd_motor_rad_s = 30.0f;
  in.observer_rad_s = sl_cfg::kHandoffObsStableRadS + 6.0f;
  in.phase_err_rad = 1.25f;  // ~72 deg (inside forward sync band +15..+110 deg)
  in.phase_valid = true;

  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::ALIGN_LOCK, out.state);
  TEST_ASSERT_TRUE(out.motor_enabled);
  TEST_ASSERT_FALSE(out.closed_loop);

  in.now_ms = sl_cfg::kAlignLockMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  TEST_ASSERT_FALSE(out.closed_loop);

  // Seed phase LPF and start stability timer.
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  // Hold continuously for kHandoffHoldMs (200 ms) -> transitions cleanly to CLOSEDLOOP_OBSERVER.
  in.now_ms += sl_cfg::kHandoffHoldMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
  TEST_ASSERT_TRUE(out.closed_loop);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.0f, out.motor_target_rad_s);
}

void test_plan_a_handoff_blocked_by_bad_phase_or_jitter() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.cmd_motor_rad_s = 30.0f;
  in.observer_rad_s = 26.0f;
  in.phase_valid = true;

  in.now_ms = 0;
  sm.step(in);
  in.now_ms = sl_cfg::kAlignLockMs;
  sm.step(in);

  // Phase outside forward sync band (-1.0 rad) must never hand off.
  in.phase_err_rad = -1.0f;
  for (int i = 0; i < 20; ++i) {
    in.now_ms += 20;
    StateOutput out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  }

  // Large alternating jitter (> +/-15 deg) inside band must also block handoff.
  for (int i = 0; i < 20; ++i) {
    in.phase_err_rad = (i % 2 == 0) ? 0.5f : 1.5f;
    in.now_ms += 20;
    StateOutput out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  }
}

void test_plan_a_soft_fallback_on_load_speed_drop() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;  // 1.5 rad/s wheel
  in.observer_rad_s = 28.0f;
  in.wheel_meas_rad_s = 1.4f;
  in.phase_err_rad = 1.20f;

  StateOutput out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  // Advance past handoff grace window.
  in.now_ms += sl_cfg::kHandoffGraceMs + 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  // Heavy obstacle load drags wheel speed below kFallbackWheelMinRadS (0.50 rad/s).
  in.wheel_meas_rad_s = 0.35f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  in.now_ms += sl_cfg::kFallbackHoldMs;
  out = sm.step(in);
  // Must fall back smoothly to OPENLOOP_RAMP (I/f), NOT dead-stop in ALIGN_LOCK.
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  TEST_ASSERT_TRUE(out.soft_fallback_triggered);
  TEST_ASSERT_FALSE(out.closed_loop);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.35f * sl_cfg::kGearRatio, out.motor_target_rad_s);

  // Sustained slow obstacle climb (> kStartupTimeoutMs) with steady AS5600 motion must stay in I/f without ALIGN_LOCK stop.
  for (int i = 0; i < 250; ++i) {
    in.now_ms += 20;
    out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  }
}

void test_plan_a_stall_resync_and_fault_latch() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;  // 1.5 rad/s wheel
  in.observer_rad_s = 25.0f;
  in.wheel_meas_rad_s = 1.4f;
  in.phase_err_rad = 1.20f;

  StateOutput out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  // Wheel still above fallback floor (0.85 rad/s) but severely lagging cmd (1.5 rad/s) -> triggers stall resync.
  in.wheel_meas_rad_s = 0.85f;
  for (uint8_t attempt = 1; attempt <= sl_cfg::kMaxResyncAttempts; ++attempt) {
    in.now_ms += 20;
    sm.step(in);
    in.now_ms += sl_cfg::kStallDetectMs;
    out = sm.step(in);
    TEST_ASSERT_TRUE(out.resync_triggered);
    TEST_ASSERT_EQUAL(DriveState::ALIGN_LOCK, out.state);
    TEST_ASSERT_EQUAL_UINT8(attempt, out.resync_count);

    // Re-enter closed loop for next stall check.
    in.wheel_meas_rad_s = 1.4f;
    in.now_ms += sl_cfg::kAlignLockMs;
    sm.step(in);
    in.now_ms += 20;
    sm.step(in);
    in.now_ms += 20;
    sm.step(in);
    in.now_ms += sl_cfg::kHandoffHoldMs;
    out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
    in.wheel_meas_rad_s = 0.85f;
  }

  // Exceeding kMaxResyncAttempts latches FAULT.
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kStallDetectMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::FAULT, out.state);
  TEST_ASSERT_EQUAL(FaultReason::STALL_MAX_RESYNC, out.fault);
  TEST_ASSERT_FALSE(out.motor_enabled);
}

void test_plan_b_slew_rate_and_outer_pi_trim() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = false;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 20.0f;  // 1.0 rad/s wheel
  in.wheel_meas_rad_s = 0.5f;  // lagging behind -> boosts I/f current without pushing frequency up

  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_GUIDED, out.state);
  TEST_ASSERT_FALSE(out.closed_loop);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.outer_trim_rad_s);
  TEST_ASSERT_TRUE(out.openloop_current_a > sl_cfg::kOpenLoopCurrentIdleA + 0.3f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, sl_cfg::kStartupAccelRadS2 * 0.02f, out.motor_target_rad_s);
}

void test_plan_a_low_speed_stays_openloop_and_boosts_dynamically() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 10.0f;  // 0.50 rad/s wheel, below kClosedLoopMinRadS (16.0)
  in.wheel_meas_rad_s = 0.50f; // tracking accurately -> idle current
  in.observer_rad_s = 25.0f;
  in.phase_err_rad = 1.30f;

  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::ALIGN_LOCK, out.state);

  in.now_ms = sl_cfg::kAlignLockMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  // Run well past kStartupTimeoutMs: stays in OPENLOOP_RAMP, idles near kOpenLoopCurrentIdleA.
  for (int i = 0; i < 250; ++i) {
    in.now_ms += 20;
    out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
    TEST_ASSERT_FALSE(out.closed_loop);
    TEST_ASSERT_FALSE(out.state_changed);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 10.0f, out.motor_target_rad_s);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, sl_cfg::kOpenLoopCurrentIdleA, out.openloop_current_a);

  // Small 1-LSB quantization lag (< kOpenLoopBoostDeadbandWheelRadS) stays at idle current.
  in.wheel_meas_rad_s = 0.44f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, sl_cfg::kOpenLoopCurrentIdleA, out.openloop_current_a);

  // Under climbing load (wheel lags to 0.10 rad/s), I/f current boosts automatically without pushing frequency up.
  in.wheel_meas_rad_s = 0.10f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_TRUE(out.openloop_current_a > sl_cfg::kOpenLoopCurrentIdleA + 0.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.outer_trim_rad_s);

  // Raising command into closed-loop range transitions cleanly after phase convergence + 200 ms hold.
  in.cmd_motor_rad_s = 28.0f;
  in.wheel_meas_rad_s = 1.30f;
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kHandoffHoldMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
  TEST_ASSERT_TRUE(out.closed_loop);
}

void test_power_cap_12v_6a_and_vin_foldback() {
  // Low speed (Vq = 1.2 V) on 6WD 0.85 A bus cap keeps full 2.2 A phase climbing torque.
  const float low_spd = sl_ctrl::computeEffectiveCurrentLimit(2.2f, 1.2f, 12.0f, sl_cfg::kMaxBusCurrentSixWheelA);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.2f, low_spd);

  // High speed (Vq = 5.5 V) on 6WD 0.85 A bus cap throttles phase current: 12*0.85 / (5.5*1.75) = 1.06 A.
  const float high_spd = sl_ctrl::computeEffectiveCurrentLimit(2.5f, 5.5f, 12.0f, sl_cfg::kMaxBusCurrentSixWheelA);
  TEST_ASSERT_TRUE(high_spd < 1.12f);
  TEST_ASSERT_TRUE(high_spd > 1.00f);

  // VIN sag to 9.5 V folds back current to 30% of normal limit.
  const float sag = sl_ctrl::computeEffectiveCurrentLimit(2.0f, 1.2f, 9.5f, sl_cfg::kMaxBusCurrentDefaultA);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f * sl_cfg::kProfileBench12V6A.vin_foldback_min_scale, sag);
}

void test_decel_slew_is_gentler_than_accel() {
  DriveStateMachine sm;
  StateInput in;
  in.decel_slew_rad_s2 = 17.5f;  // Test profile-specific deceleration instead of the default.
  in.cmd_motor_rad_s = 30.0f;
  in.now_ms = 0;
  sm.step(in);
  for (int i = 1; i <= 25; ++i) {
    in.now_ms = static_cast<uint32_t>(i * 20);
    sm.step(in);
  }
  // The profile decel limit is 17.5 rad/s^2: 0.35 rad/s per 20 ms step.
  in.cmd_motor_rad_s = 2.0f;
  in.now_ms += 20;
  const StateOutput before = sm.step(in);
  in.now_ms += 20;
  const StateOutput after = sm.step(in);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 17.5f * 0.02f,
                           before.motor_target_rad_s - after.motor_target_rad_s);
}

void test_handoff_current_ff_forward_and_reverse() {
  // Forward load: phase_err = +45 deg -> cos(45 deg) * 2.0 A = +1.414 A (capped at 0.85 * 2.0 = 1.7 A).
  const float fwd = sl_ctrl::computeHandoffCurrentFf(2.0f, 0.785398f, 30.0f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.414f, fwd);

  // Forward no-load: phase_err = +90 deg -> 0 A.
  const float noload = sl_ctrl::computeHandoffCurrentFf(2.0f, 1.570796f, 30.0f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, noload);

  // Reverse load: phase_err = +135 deg -> cos(135 deg) * 2.0 A = -1.414 A.
  const float rev = sl_ctrl::computeHandoffCurrentFf(2.0f, 2.356194f, -30.0f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, -1.414f, rev);
}

void test_reversal_grace_suppresses_backlash_false_stall() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = false;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 20.0f;
  in.wheel_meas_rad_s = 1.0f;

  in.now_ms = 0;
  sm.step(in);

  // Reverse direction: wheel still moving +0.5 rad/s during 1/20 gearbox backlash take-up.
  in.cmd_motor_rad_s = -20.0f;
  in.wheel_meas_rad_s = 0.5f;
  in.now_ms = 20;
  sm.step(in);

  // Even if stall duration is checked right before reversal grace expires, no resync should fire yet.
  in.now_ms = 20 + sl_cfg::kReversalGraceMs - 20;
  StateOutput out = sm.step(in);
  TEST_ASSERT_FALSE(out.resync_triggered);
  TEST_ASSERT_EQUAL_UINT8(0, out.resync_count);

  // After 24.85-day half-rollover (0x80000001u), stall detection must remain active (not masked by grace).
  DriveStateMachine sm_wrap;
  StateInput in_wrap;
  in_wrap.use_observer = false;
  in_wrap.outer_loop_enabled = true;
  in_wrap.as5600_ok = true;
  in_wrap.cmd_motor_rad_s = 20.0f;
  in_wrap.wheel_meas_rad_s = 0.0f;
  in_wrap.now_ms = 0x80000001u;
  sm_wrap.step(in_wrap);
  in_wrap.now_ms += sl_cfg::kStallDetectMs;
  out = sm_wrap.step(in_wrap);
  TEST_ASSERT_TRUE(out.resync_triggered);
  TEST_ASSERT_EQUAL_UINT8(1, out.resync_count);
}

void test_slow_observer_lock_warning_after_15s() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;
  in.observer_rad_s = 5.0f;   // Observer never locks
  in.wheel_meas_rad_s = 0.3f; // Wheel is making slow climbing progress (>= 0.15 rad/s)
  in.phase_err_rad = 1.2f;

  in.now_ms = 0;
  sm.step(in);
  in.now_ms = sl_cfg::kAlignLockMs;
  sm.step(in);

  bool warned = false;
  for (int i = 0; i < 800; ++i) {
    in.now_ms += 20;
    StateOutput out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
    if (out.observer_lock_slow) warned = true;
  }
  TEST_ASSERT_TRUE(warned);
}

void test_active_flux_ortega_tracks_salient_ipmsm_with_deadtime() {
  // Simulate LA8308 (20PP, R_ph=0.074, R_extra=0.025, Ld=45uH, Lq=72.2uH, KV=90) at 4.0 motor rps
  // under 1.5 A q-axis load WITH 0.20 V EG2133 dead-time voltage distortion injected into u_cmd.
  sl_ctrl::ObserverParams p;
  p.pole_pairs = 20;
  p.r_ph_ohms = 0.074f;
  p.r_extra_ohms = 0.025f;
  p.ld_h = 0.0000450f;
  p.lq_h = 0.0000722f;
  p.flux_linkage_wb = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(90.0f, 20);
  p.v_deadtime_v = 0.20f;
  p.i_deadtime_thresh_a = 0.15f;
  p.ortega_gain_rad_s = 1200.0f;
  p.pll_bw_rad_s = 180.0f;
  p.pll_damping = 0.85f;
  p.pll_enc_guide_gain_rad_s = 12.0f;
  p.leso_gain_rad_s = 40.0f;
  p.leso_limit_v = 0.35f;

  sl_ctrl::ActiveFluxOrtegaCore obs(p);
  obs.reset(0.5f, 0.0f);  // Deliberate initial phase & speed mismatch

  const float r_eff = p.r_ph_ohms + p.r_extra_ohms;
  const float omega_m = 4.0f * 6.28318530718f;  // 4.0 motor rps (~25.13 rad/s)
  const float omega_e = omega_m * static_cast<float>(p.pole_pairs);
  const float id = 0.0f;
  const float iq = 1.5f;
  const float dt = 0.0002f;  // 5 kHz loopFOC

  float theta_true = 0.0f;
  for (int k = 0; k < 1500; ++k) {  // 0.30 s simulation
    theta_true += omega_e * dt;
    const float c = std::cos(theta_true);
    const float s = std::sin(theta_true);

    // True salient IPMSM dq voltages: vd = R*id - we*Lq*iq, vq = R*iq + we*(Ld*id + psi_m)
    const float vd_true = r_eff * id - omega_e * p.lq_h * iq;
    const float vq_true = r_eff * iq + omega_e * (p.ld_h * id + p.flux_linkage_wb);

    const float i_alpha = id * c - iq * s;
    const float i_beta = id * s + iq * c;
    const float u_alpha_true = vd_true * c - vq_true * s;
    const float u_beta_true = vd_true * s + vq_true * c;

    // Inverter commands must overcome 3-phase EG2133 dead-time drop (abc -> Clarke projection).
    constexpr float kSqrt3Over2 = 0.8660254037844386f;
    constexpr float kInvSqrt3 = 0.5773502691896257f;
    const float i_a = i_alpha;
    const float i_b = -0.5f * i_alpha + kSqrt3Over2 * i_beta;
    const float i_c = -0.5f * i_alpha - kSqrt3Over2 * i_beta;
    const float s_a = std::tanh(i_a / p.i_deadtime_thresh_a);
    const float s_b = std::tanh(i_b / p.i_deadtime_thresh_a);
    const float s_c = std::tanh(i_c / p.i_deadtime_thresh_a);
    const float u_alpha_cmd = u_alpha_true + (2.0f / 3.0f) * p.v_deadtime_v * (s_a - 0.5f * (s_b + s_c));
    const float u_beta_cmd = u_beta_true + kInvSqrt3 * p.v_deadtime_v * (s_b - s_c);

    obs.step(u_alpha_cmd, u_beta_cmd, i_alpha, i_beta, dt, omega_e, true);
  }

  const float angle_err_deg =
      std::fabs(sl_ctrl::wrapAnglePi(obs.electricalAngleRad() - theta_true)) * (180.0f / 3.14159265f);
  TEST_ASSERT_TRUE(obs.fluxValid());
  TEST_ASSERT_TRUE(angle_err_deg < 6.0f);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, omega_m, obs.omegaMechRadS());
}

void test_active_power_damper_zero_dc_and_negative_ac_feedback() {
  sl_ctrl::ActivePowerDamper damper(0.35f, 3.0f, 8.0f);
  // Constant load power: steady-state damping delta must decay to ~0 (zero DC speed error).
  float delta = 0.0f;
  for (int i = 0; i < 400; ++i) {
    delta = damper.update(3.0f, 0.0f, 1.2f, 0.0f, 0.1f, 0.005f);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, delta);

  // Sudden positive power surge must produce negative speed correction to damp oscillation.
  const float surge_delta = damper.update(4.5f, 0.0f, 1.8f, 0.0f, 0.1f, 0.005f);
  TEST_ASSERT_TRUE(surge_delta < -0.5f);
}

void test_decoupling_feedforward_signs_and_clamping() {
  const sl_ctrl::DqFeedForward ff = sl_ctrl::computeDecouplingFeedForward(
      40.0f, 20, 90.0f, 0.0000450f, 0.0000722f, 0.2f, 1.5f, 5.5f);
  // Vd_ff = -k_dec * we * Lq * Iq < 0, Vq_ff > 0 (BEMF + we * Ld * Id)
  TEST_ASSERT_TRUE(ff.vd_v < -0.05f);
  TEST_ASSERT_TRUE(ff.vq_v > 1.5f);
  TEST_ASSERT_TRUE(std::fabs(ff.vq_v) <= 5.5f * sl_cfg::kFeedForwardVoltageMaxRatio + 0.01f);
}

void test_alpha_beta_filter_tracks_constant_wheel_velocity() {
  sl_ctrl::AlphaBetaFilter filt(sl_cfg::kAs5600Alpha, sl_cfg::kAs5600Beta);
  const float true_vel = 1.25f;  // rad/s wheel
  const float dt = 0.01f;        // 100 Hz
  const float lsb = 6.28318530718f / 4096.0f;
  for (int k = 0; k <= 120; ++k) {
    const float true_pos = true_vel * static_cast<float>(k) * dt;
    const float quant_pos = std::round(true_pos / lsb) * lsb;
    filt.update(quant_pos, dt);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.05f, true_vel, filt.velocityRadS());
}

void test_adaptive_if_current_preempts_on_high_power() {
  const float psi = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(90.0f, 20);
  // Wheel has not slowed down yet (err = 0), but active power is high -> current pre-emptively rises.
  const float cur = sl_ctrl::computeAdaptiveIfCurrent(
      20.0f, 1.0f, true, true, 2.2f, psi, 20, sl_cfg::kOpenLoopCurrentIdleA, 1.5f);
  TEST_ASSERT_TRUE(cur > sl_cfg::kOpenLoopCurrentIdleA + 0.25f);
  TEST_ASSERT_TRUE(cur <= 1.5f);
}

void test_pulse_ipd_recovers_salient_angle_and_polarity() {
  // True rotor +d axis at 135 deg (2.356 rad): 2nd-harmonic saliency peaks at 135 & 315 deg,
  // while magnetic saturation makes +135 deg slightly higher than 315 deg.
  const float true_rad = 135.0f * (3.14159265f / 180.0f);
  float peaks[6];
  for (int k = 0; k < 6; ++k) {
    const float theta = static_cast<float>(k) * (6.28318530718f / 6.0f);
    peaks[k] = 0.85f + 0.16f * std::cos(2.0f * (theta - true_rad)) +
               0.04f * std::cos(theta - true_rad);
  }
  const sl_ctrl::IpdResult res = sl_ctrl::computeIpdElectricalAngle(peaks);
  TEST_ASSERT_TRUE(res.valid);
  TEST_ASSERT_TRUE(res.confidence > 0.10f);
  const float err_deg =
      std::fabs(sl_ctrl::wrapAnglePi(res.elec_angle_rad - true_rad)) * (180.0f / 3.14159265f);
  TEST_ASSERT_TRUE(err_deg < 3.0f);

  // Flat currents (no saliency) must report invalid.
  const float flat[6] = {0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f};
  TEST_ASSERT_FALSE(sl_ctrl::computeIpdElectricalAngle(flat).valid);
}

void test_ovp_regen_foldback_curve() {
  const auto& bench = sl_cfg::kProfileBench12V6A;
  const float mid = 0.5f * (bench.vin_ovp_foldback_v + bench.vin_ovp_hard_v);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, sl_ctrl::computeOvpRegenScale(12.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f,
                           sl_ctrl::computeOvpRegenScale(bench.vin_ovp_foldback_v));
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, sl_ctrl::computeOvpRegenScale(mid, bench));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f,
                           sl_ctrl::computeOvpRegenScale(bench.vin_ovp_hard_v, bench));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::computeOvpRegenScale(14.5f));
  const auto& lipo = sl_cfg::kProfileLiPo3SProd;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f,
                           sl_ctrl::computeOvpRegenScale(lipo.vin_ovp_foldback_v, lipo));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f,
                           sl_ctrl::computeOvpRegenScale(lipo.vin_ovp_hard_v, lipo));
}

void test_clamp_and_state_machine_reject_nan_inf() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::clampValue(NAN, -75.0f, 75.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::clampValue(INFINITY, -75.0f, 75.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::clampValue(-INFINITY, -75.0f, 75.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, sl_ctrl::clampValue(NAN, 1.0f, 5.0f));

  DriveStateMachine sm;
  StateInput in;
  in.use_observer = false;
  in.cmd_motor_rad_s = NAN;
  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::IDLE, out.state);
  TEST_ASSERT_FALSE(out.motor_enabled);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.motor_target_rad_s);

  in.cmd_motor_rad_s = INFINITY;
  in.now_ms = 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::IDLE, out.state);
  TEST_ASSERT_FALSE(out.motor_enabled);
}

void test_effective_current_limit_low_request_and_nan_vin() {
  // Requested limit below 0.25 A must never be boosted above requested_limit_a.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.10f,
                           sl_ctrl::computeEffectiveCurrentLimit(0.10f, 1.2f, 12.0f, 2.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f,
                           sl_ctrl::computeEffectiveCurrentLimit(0.0f, 1.2f, 12.0f, 2.5f));
  // NaN VIN must conservatively apply full sag foldback rather than 1.0x.
  const float nan_vin = sl_ctrl::computeEffectiveCurrentLimit(2.0f, 1.2f, NAN, 2.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f * sl_cfg::kProfileBench12V6A.vin_foldback_min_scale, nan_vin);
}

void test_plan_a_reverse_handoff_to_closed_loop() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.cmd_motor_rad_s = -30.0f;
  in.observer_rad_s = -(sl_cfg::kHandoffObsStableRadS + 6.0f);
  in.phase_err_rad = 2.10f;  // ~120 deg (inside reverse sync band +70..+165 deg)
  in.phase_valid = true;

  StateOutput out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
  TEST_ASSERT_TRUE(out.closed_loop);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -30.0f, out.motor_target_rad_s);
}

void test_resync_count_resets_after_clean_run() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = false;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 20.0f;  // 1.0 rad/s wheel
  in.wheel_meas_rad_s = 0.0f;  // Stalled

  in.now_ms = 0;
  sm.step(in);
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kStallDetectMs;
  StateOutput out = sm.step(in);
  TEST_ASSERT_TRUE(out.resync_triggered);
  TEST_ASSERT_EQUAL_UINT8(1, out.resync_count);

  // Resume clean tracking for > kResyncClearCleanMs (10 s) -> resync_count resets to 0.
  in.wheel_meas_rad_s = 1.0f;
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kResyncClearCleanMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL_UINT8(0, out.resync_count);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_GUIDED, out.state);
}

void test_active_power_damper_reverse_sign_convention() {
  sl_ctrl::ActivePowerDamper damper(0.35f, 3.0f, 8.0f);
  for (int i = 0; i < 200; ++i) {
    damper.update(3.0f, 0.0f, 1.2f, 0.0f, 0.1f, 0.005f);
  }
  const float surge_delta = damper.update(4.5f, 0.0f, 1.8f, 0.0f, 0.1f, 0.005f);
  TEST_ASSERT_TRUE(surge_delta < -0.5f);
  // In reverse (move_target < 0), applying dir * surge_delta must reduce speed magnitude toward 0.
  const float move_target = -30.0f;
  const float dir = (move_target >= 0.0f) ? 1.0f : -1.0f;
  const float damped = move_target + dir * surge_delta;
  TEST_ASSERT_TRUE(std::fabs(damped) < std::fabs(move_target));
}

void test_active_flux_ortega_stable_at_high_gain_and_large_dt() {
  sl_ctrl::ObserverParams p;
  p.ortega_gain_rad_s = sl_cfg::kOrtegaGainMaxRadS;  // 5000 rad/s upper bound
  p.flux_linkage_wb = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(90.0f, 20);
  sl_ctrl::ActiveFluxOrtegaCore obs(p);
  obs.reset(0.0f, 0.0f);

  // Inject large dt spikes (20 ms) and high gain: must stay finite and bounded without oscillation.
  for (int k = 0; k < 100; ++k) {
    obs.step(0.5f, 0.2f, 1.0f, -0.5f, 0.02f, 200.0f, true);
    TEST_ASSERT_TRUE(std::isfinite(obs.electricalAngleRad()));
    TEST_ASSERT_TRUE(std::isfinite(obs.omegaElecRadS()));
    TEST_ASSERT_TRUE(std::isfinite(obs.fluxNormWb()));
    TEST_ASSERT_TRUE(obs.fluxNormWb() < p.flux_linkage_wb * 4.0f);
  }
}

void test_ovp_regen_foldback_non_finite_fails_safe() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::computeOvpRegenScale(NAN));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::computeOvpRegenScale(INFINITY));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sl_ctrl::computeOvpRegenScale(-INFINITY));
}

void test_peak_phase_current_normal_and_non_finite_fails_safe() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.5f, sl_ctrl::computePeakPhaseCurrent(1.0f, 1.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, sl_ctrl::computePeakPhaseCurrent(-3.0f, 1.0f));
  TEST_ASSERT_FALSE(std::isfinite(sl_ctrl::computePeakPhaseCurrent(NAN, 0.5f)));
  TEST_ASSERT_FALSE(std::isfinite(sl_ctrl::computePeakPhaseCurrent(0.5f, INFINITY)));
  TEST_ASSERT_FALSE(std::isfinite(sl_ctrl::computePeakPhaseCurrent(3.0e38f, 3.0e38f)));
}

void test_sl_leaky_debounce_rollover_backwards_and_extremes() {
  sl_ctrl::LeakyDebounce db;
  // Brief ripple dip must not wipe out accumulated overcurrent time.
  TEST_ASSERT_FALSE(db.update(1000u, true, 50u));
  TEST_ASSERT_FALSE(db.update(1030u, true, 50u));
  TEST_ASSERT_FALSE(db.update(1040u, false, 50u));  // decays 30 -> 20 ms
  TEST_ASSERT_TRUE(db.update(1070u, true, 50u));    // 20 + 30 = 50 ms -> trips

  // uint32_t rollover across 0xFFFFFFFF -> 0x00000000.
  db.reset();
  TEST_ASSERT_FALSE(db.update(0xFFFFFFF0u, true, 30u));
  TEST_ASSERT_FALSE(db.update(0x00000000u, true, 30u));  // +16 ms
  TEST_ASSERT_TRUE(db.update(0x00000010u, true, 30u));   // +16 ms -> 32 >= 30 ms

  // Backwards timestamp jump must contribute 0 ms instead of tripping.
  db.reset();
  TEST_ASSERT_FALSE(db.update(500u, true, 30u));
  TEST_ASSERT_FALSE(db.update(450u, true, 30u));
  TEST_ASSERT_EQUAL_UINT32(0u, db.accum_ms);

  // Zero trip_ms trips immediately when active.
  db.reset();
  TEST_ASSERT_TRUE(db.update(10u, true, 0u));

  // Huge trip_ms must not overflow uint32_t accumulator.
  db.reset();
  TEST_ASSERT_FALSE(db.update(0u, true, 0xFFFFFFFFu));
  TEST_ASSERT_FALSE(db.update(50u, true, 0xFFFFFFFFu));
  TEST_ASSERT_EQUAL_UINT32(50u, db.accum_ms);
}

void test_active_power_damper_and_alpha_beta_resist_non_finite_and_overflow() {
  sl_ctrl::ActivePowerDamper bad_damper(NAN, -5.0f, INFINITY);
  TEST_ASSERT_TRUE(std::isfinite(bad_damper.update(3.0f, 0.0f, 1.0f, 0.0f, 0.1f, 0.005f)));

  sl_ctrl::ActivePowerDamper damper(0.35f, 3.0f, 8.0f);
  TEST_ASSERT_TRUE(std::isfinite(damper.update(3.0f, 0.0f, 1.0f, 0.0f, 0.1f, 0.005f)));
  // Huge overflow input must not poison internal LPF state.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, damper.update(1e30f, 0.0f, 1e30f, 0.0f, 0.1f, 0.005f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, damper.update(NAN, 0.0f, 1.0f, 0.0f, 0.1f, 0.005f));
  TEST_ASSERT_TRUE(std::isfinite(damper.update(3.0f, 0.0f, 1.0f, 0.0f, 0.1f, 0.005f)));
  TEST_ASSERT_TRUE(std::isfinite(damper.activePowerW()));

  sl_ctrl::AlphaBetaFilter bad_filt(NAN, 5.0f);
  bad_filt.update(1.0f, 0.01f);
  bad_filt.update(NAN, 0.01f);
  bad_filt.update(1e38f, 1e-6f);
  TEST_ASSERT_TRUE(std::isfinite(bad_filt.positionRad()));
  TEST_ASSERT_TRUE(std::isfinite(bad_filt.velocityRadS()));
}

void test_adaptive_if_current_handles_nan_and_negative_idle() {
  const float psi = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(90.0f, 20);
  // NaN wheel or cmd measurement with active outer loop must fail safe to max current rather than NaN.
  const float nan_wheel = sl_ctrl::computeAdaptiveIfCurrent(
      20.0f, NAN, true, true, 0.5f, psi, 20, sl_cfg::kOpenLoopCurrentIdleA, 1.8f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.8f, nan_wheel);

  const float nan_cmd = sl_ctrl::computeAdaptiveIfCurrent(
      NAN, 1.0f, true, true, 0.0f, psi, 20, sl_cfg::kOpenLoopCurrentIdleA, 1.8f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.8f, nan_cmd);

  // Negative idle_a clamps cleanly to >= 0 when wheel tracks command with zero load power.
  const float neg_idle = sl_ctrl::computeAdaptiveIfCurrent(
      20.0f, 1.0f, true, true, 0.0f, psi, 20, -0.5f, 1.8f);
  TEST_ASSERT_TRUE(std::isfinite(neg_idle));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, neg_idle);
}

void test_observer_sanitizes_bad_params_and_resists_huge_currents() {
  sl_ctrl::ObserverParams bad;
  bad.pole_pairs = 0;
  bad.r_ph_ohms = -1.0f;
  bad.r_extra_ohms = NAN;
  bad.ld_h = NAN;
  bad.lq_h = -0.1f;
  bad.flux_linkage_wb = 0.0f;
  bad.ortega_gain_rad_s = -100.0f;
  bad.pll_bw_rad_s = -10.0f;
  bad.pll_damping = 0.0f;
  sl_ctrl::ActiveFluxOrtegaCore obs(bad);
  obs.step(1.0f, 0.5f, 1.0f, 0.5f, 0.0002f, 100.0f, true);
  obs.step(1.0f, 0.5f, 1e25f, -1e25f, 0.0002f, 100.0f, true);
  TEST_ASSERT_TRUE(std::isfinite(obs.electricalAngleRad()));
  TEST_ASSERT_TRUE(std::isfinite(obs.omegaElecRadS()));
  TEST_ASSERT_TRUE(std::isfinite(obs.omegaMechRadS()));
  TEST_ASSERT_TRUE(std::isfinite(obs.fluxNormWb()));
}

void test_state_machine_nan_wheel_and_v_dq_and_backwards_dt() {
  // NaN v_dq_mag_v must fall back conservatively to kVoltageLimitMaxV rather than skipping bus cap.
  const float lim_nan_v = sl_ctrl::computeEffectiveCurrentLimit(
      2.5f, NAN, 12.0f, sl_cfg::kMaxBusCurrentSixWheelA);
  TEST_ASSERT_TRUE(std::isfinite(lim_nan_v));
  TEST_ASSERT_TRUE(lim_nan_v < 1.0f);

  // NaN wheel speed during closed-loop run must trigger soft fallback instead of being ignored.
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;
  in.observer_rad_s = 28.0f;
  in.wheel_meas_rad_s = 1.4f;
  in.phase_err_rad = 1.20f;
  StateOutput out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
  in.now_ms += sl_cfg::kHandoffGraceMs + 20;
  sm.step(in);

  in.wheel_meas_rad_s = NAN;
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kFallbackHoldMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  TEST_ASSERT_TRUE(out.soft_fallback_triggered);

  // NaN wheel speed in open-loop guided mode must trigger stall resync after kStallDetectMs.
  DriveStateMachine sm_stall;
  StateInput in_stall;
  in_stall.use_observer = false;
  in_stall.outer_loop_enabled = true;
  in_stall.as5600_ok = true;
  in_stall.cmd_motor_rad_s = 20.0f;
  in_stall.wheel_meas_rad_s = NAN;
  in_stall.now_ms = 0;
  sm_stall.step(in_stall);
  in_stall.now_ms += 20;
  sm_stall.step(in_stall);
  in_stall.now_ms += sl_cfg::kStallDetectMs;
  out = sm_stall.step(in_stall);
  TEST_ASSERT_TRUE(out.resync_triggered);

  // Backwards now_ms jump must use 1 ms step instead of huge 200 ms ramp jump.
  DriveStateMachine sm_back;
  StateInput in_back;
  in_back.use_observer = false;
  in_back.cmd_motor_rad_s = 30.0f;
  in_back.now_ms = 1000u;
  const StateOutput before_back = sm_back.step(in_back);
  in_back.now_ms = 900u;
  const StateOutput after_back = sm_back.step(in_back);
  TEST_ASSERT_TRUE((after_back.motor_target_rad_s - before_back.motor_target_rad_s) < 0.2f);
}

void test_mtpa_computes_negative_id_and_respects_current_circle() {
  const float psi = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(90.0f, 20);
  // Salient LA8308 (Ld=45 uH < Lq=72.2 uH) must yield negative id* when iq > 0.
  const float id_opt = sl_ctrl::computeMtpaId(1.5f, psi, 0.0000450f, 0.0000722f, 0.80f, 2.0f);
  TEST_ASSERT_TRUE(id_opt < -0.01f);
  TEST_ASSERT_TRUE(id_opt >= -0.80f);
  TEST_ASSERT_TRUE(std::hypot(id_opt, 1.5f) <= 2.0f + 1e-4f);

  // When iq is already at the current limit, id* must clamp to 0 to stay inside the circle.
  const float id_sat = sl_ctrl::computeMtpaId(2.0f, psi, 0.0000450f, 0.0000722f, 0.80f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, id_sat);

  // Non-salient motor (Ld >= Lq) must return 0.
  const float id_spmsm = sl_ctrl::computeMtpaId(1.5f, psi, 0.0000700f, 0.0000700f, 0.80f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, id_spmsm);
}

void test_deadtime_dq_comp_matches_clarke_park_sign_and_bounds() {
  // Positive q-axis current must produce positive q-axis dead-time compensation voltage.
  const sl_ctrl::DqFeedForward comp =
      sl_ctrl::computeDeadTimeDqComp(0.0f, 1.5f, 0.7f, 0.20f, 0.15f);
  TEST_ASSERT_TRUE(comp.vq_v > 0.12f);
  TEST_ASSERT_TRUE(comp.vq_v < 0.30f);
  TEST_ASSERT_TRUE(std::fabs(comp.vd_v) < 0.10f);

  // Zero current yields zero compensation.
  const sl_ctrl::DqFeedForward zero =
      sl_ctrl::computeDeadTimeDqComp(0.0f, 0.0f, 0.7f, 0.20f, 0.15f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, zero.vq_v);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, zero.vd_v);
}

void test_dual_feedback_speed_controller_tracks_as5600_and_anti_windups() {
  sl_ctrl::DualFeedbackSpeedController ctrl(sl_cfg::kDualVelKp, sl_cfg::kDualVelKi,
                                            sl_cfg::kDualVelKb, sl_cfg::kDualVelIqSlewAPerS);
  ctrl.reset(0.5f);
  // Observer matches cmd (err_p = 0), but AS5600 wheel lags slightly -> I-term smoothly increases iq.
  float iq = 0.0f;
  for (int i = 0; i < 100; ++i) {
    iq = ctrl.update(30.0f, 30.0f, 1.40f, true, 2.0f, 0.01f);
  }
  TEST_ASSERT_TRUE(iq > 1.0f);
  TEST_ASSERT_TRUE(iq <= 2.0f);

  // Under heavy saturation against low limit (0.8 A), back-calculation prevents runaway windup.
  for (int i = 0; i < 200; ++i) {
    iq = ctrl.update(40.0f, 10.0f, 0.50f, true, 0.8f, 0.01f);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.8f, iq);
  TEST_ASSERT_TRUE(ctrl.integrator() <= 0.8f + 1e-4f);
}

void test_two_point_flux_and_deadtime_identification() {
  const int pp = 20;
  const float true_psi = 0.00320f;
  const float true_vdt = 0.22f;
  const float w1_m = 3.0f * 6.28318530718f;
  const float w2_m = 6.0f * 6.28318530718f;
  // Separated orthogonal d/q voltages: d-axis BEMF = psi*w_e, q-axis = V_dt + viscous friction*w_e.
  const float vd1 = true_psi * (w1_m * pp);
  const float vd2 = true_psi * (w2_m * pp);
  const float vq1 = true_vdt + 0.00008f * (w1_m * pp);
  const float vq2 = true_vdt + 0.00008f * (w2_m * pp);

  const sl_ctrl::FluxDeadTimeIdResult res =
      sl_ctrl::computeFluxAndDeadTimeFromTwoPoint(w1_m, vd1, vq1, w2_m, vd2, vq2, pp);
  TEST_ASSERT_TRUE(res.valid);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, true_psi, res.flux_linkage_wb);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, true_vdt, res.v_deadtime_v);
  TEST_ASSERT_TRUE(res.kv_rating > 80.0f && res.kv_rating < 95.0f);
}

void test_observer_vin_scale_compensates_supply_sag() {
  sl_ctrl::ObserverParams p;
  p.pole_pairs = 20;
  p.r_ph_ohms = 0.074f;
  p.r_extra_ohms = 0.025f;
  p.ld_h = 0.0000450f;
  p.lq_h = 0.0000722f;
  p.flux_linkage_wb = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(90.0f, 20);
  p.v_deadtime_v = 0.0f;

  sl_ctrl::ActiveFluxOrtegaCore obs(p);
  sl_ctrl::ActiveFluxOrtegaCore obs_unscaled(p);
  const float r_eff = p.r_ph_ohms + p.r_extra_ohms;
  const float omega_m = 4.0f * 6.28318530718f;
  const float omega_e = omega_m * static_cast<float>(p.pole_pairs);
  obs.reset(0.2f, omega_e * 0.8f);
  obs_unscaled.reset(0.2f, omega_e * 0.8f);

  const float dt = 0.0002f;
  const float vin_scale = 10.0f / 12.0f;  // Supply sagged from 12 V to 10 V
  float theta_true = 0.0f;

  for (int k = 0; k < 2500; ++k) {
    theta_true += omega_e * dt;
    const float c = std::cos(theta_true);
    const float s = std::sin(theta_true);
    const float iq = 1.2f;
    const float vd_true = -omega_e * p.lq_h * iq;
    const float vq_true = r_eff * iq + omega_e * p.flux_linkage_wb;
    const float i_alpha = -iq * s;
    const float i_beta = iq * c;
    // Commanded voltage before 10/12 V sag is 1/vin_scale times actual applied voltage.
    const float u_alpha_cmd = (vd_true * c - vq_true * s) / vin_scale;
    const float u_beta_cmd = (vd_true * s + vq_true * c) / vin_scale;
    obs.step(u_alpha_cmd, u_beta_cmd, i_alpha, i_beta, dt, omega_e, true, vin_scale);
    obs_unscaled.step(u_alpha_cmd, u_beta_cmd, i_alpha, i_beta, dt, omega_e, true, 1.0f);
  }

  const float angle_err_deg =
      std::fabs(sl_ctrl::wrapAnglePi(obs.electricalAngleRad() - theta_true)) * (180.0f / 3.14159265f);
  TEST_ASSERT_TRUE(obs.fluxValid());
  TEST_ASSERT_FLOAT_WITHIN(6.0f, 0.0f, angle_err_deg);
  TEST_ASSERT_FLOAT_WITHIN(0.10f, 1.0f, obs.fluxRatio());
  TEST_ASSERT_TRUE(std::fabs(obs_unscaled.fluxRatio() - 1.0f) >
                   std::fabs(obs.fluxRatio() - 1.0f) + 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, omega_m, obs.omegaMechRadS());
}

void test_handoff_gated_by_flux_norm_and_as5600_speed_match() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;
  in.observer_rad_s = 28.0f;
  in.wheel_meas_rad_s = 1.40f;  // 28.0 motor rad/s
  in.phase_err_rad = 1.25f;
  in.phase_valid = true;

  // Bad flux_norm_ratio (0.50 < 0.75) must block handoff.
  in.flux_norm_ratio = 0.50f;
  StateOutput out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  // Good flux_norm_ratio but huge observer vs AS5600 speed mismatch must also block handoff.
  sm.reset();
  in.flux_norm_ratio = 1.0f;
  in.wheel_meas_rad_s = 0.70f;  // 14.0 motor rad/s vs observer 28.0 rad/s -> err 14 > 7.5
  out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  // Matching AS5600 speed and converged flux_norm_ratio allows handoff cleanly.
  sm.reset();
  in.wheel_meas_rad_s = 1.40f;
  out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
}

void test_preemptive_desync_guard_falls_back_before_oc() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;
  in.observer_rad_s = 29.0f;
  in.wheel_meas_rad_s = 1.45f;
  in.phase_err_rad = 1.20f;
  in.flux_norm_ratio = 1.0f;
  in.id_meas_a = 0.0f;

  StateOutput out = driveToClosedLoop(sm, in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  in.now_ms += sl_cfg::kHandoffGraceMs + 20;
  sm.step(in);

  // Sudden |id| surge (> 1.6 A) must trigger pre-emptive soft fallback to OPENLOOP_RAMP after 80 ms.
  in.id_meas_a = 2.0f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  in.now_ms += sl_cfg::kDesyncDetectMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  TEST_ASSERT_TRUE(out.soft_fallback_triggered);
  TEST_ASSERT_TRUE(out.desync_fallback_triggered);
  TEST_ASSERT_EQUAL_UINT8(1, out.resync_count);

  // Repeated consecutive desyncs must latch STALL_MAX_RESYNC instead of chattering forever.
  for (uint8_t attempt = 0; attempt < sl_cfg::kMaxResyncAttempts; ++attempt) {
    in.id_meas_a = 0.0f;
    for (int i = 0; i < 60 && out.state != DriveState::CLOSEDLOOP_OBSERVER; ++i) {
      in.now_ms += 20;
      out = sm.step(in);
    }
    TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
    in.now_ms += sl_cfg::kHandoffGraceMs + 20;
    sm.step(in);
    in.id_meas_a = 2.0f;
    in.now_ms += 20;
    sm.step(in);
    in.now_ms += sl_cfg::kDesyncDetectMs;
    out = sm.step(in);
  }
  TEST_ASSERT_EQUAL(DriveState::FAULT, out.state);
  TEST_ASSERT_EQUAL(FaultReason::STALL_MAX_RESYNC, out.fault);
  TEST_ASSERT_FALSE(out.motor_enabled);
}

void test_low_speed_if_slip_slowback_reduces_frequency() {
  // Small lag inside threshold -> scale = 1.0.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f,
                           sl_ctrl::computeIfSlipSlowbackScale(10.0f, 0.40f, true, true));
  // Heavy lag -> scale drops toward kIfSlipSlowbackMinScale (0.55) to avoid synchronous pull-out.
  const float scale = sl_ctrl::computeIfSlipSlowbackScale(10.0f, 0.10f, true, true);
  TEST_ASSERT_TRUE(scale < 0.80f);
  TEST_ASSERT_TRUE(scale >= sl_cfg::kIfSlipSlowbackMinScale);
}


void test_power_profiles_enforce_hardware_limits() {
  const auto& bench = sl_cfg::kProfileBench12V6A;
  const auto& lipo = sl_cfg::kProfileLiPo3SProd;
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(sl_cfg::kAbsolutePhaseLimitA, lipo.phase_current_limit_a);
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(sl_cfg::kAbsoluteOcTripA, bench.oc_trip_a);
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(sl_cfg::kAbsoluteOcTripA, lipo.oc_trip_a);
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(sl_cfg::kAbsoluteHardOcTripA, bench.hard_oc_trip_a);
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(sl_cfg::kAbsoluteHardOcTripA, lipo.hard_oc_trip_a);
  TEST_ASSERT_EQUAL_FLOAT(9.9f, lipo.vin_uvlo_trip_v);
  TEST_ASSERT_EQUAL_FLOAT(0.85f, bench.max_bus_current_a);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, lipo.max_bus_current_a);
}


void test_stream_decoder_recovers_from_stray_header() {
  sl_proto::StreamDecoder decoder;
  sl_proto::Frame frame;
  // A lone 0xAA (noise) must not permanently latch binary mode.
  TEST_ASSERT_FALSE(decoder.feedByte(0xAA, &frame));
  TEST_ASSERT_TRUE(decoder.inFrame());
  TEST_ASSERT_EQUAL_UINT32(1, static_cast<uint32_t>(decoder.bufferedBytes()));
  TEST_ASSERT_FALSE(decoder.feedByte('S', &frame));
  TEST_ASSERT_FALSE(decoder.inFrame());
  TEST_ASSERT_EQUAL_UINT32(0, static_cast<uint32_t>(decoder.bufferedBytes()));
  // A valid frame still decodes after the stray byte.
  uint8_t buf[sl_proto::kMaxFrameSize];
  sl_proto::DualVelCommand cmd{100, -100, 1};
  const size_t n = sl_proto::EncodeDualVel(buf, sizeof(buf), 7, cmd);
  bool decoded = false;
  for (size_t i = 0; i < n; ++i) {
    if (decoder.feedByte(buf[i], &frame)) decoded = true;
  }
  TEST_ASSERT_TRUE(decoded);
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kCmdDualVel, static_cast<uint8_t>(frame.type));
}

void test_thermal_i2t_derates_then_trips() {
  sl_ctrl::ThermalI2tGuard guard;
  auto u = guard.update(2.2f, 0.01f);
  TEST_ASSERT_FALSE(u.warn);
  TEST_ASSERT_FALSE(u.trip);
  for (int i = 0; i < 2000; ++i) u = guard.update(2.2f, 0.01f);
  TEST_ASSERT_TRUE(u.warn);
  TEST_ASSERT_FALSE(u.trip);
  TEST_ASSERT_LESS_THAN_FLOAT(1.0f, u.current_scale);
  for (int i = 0; i < 3000 && !u.trip; ++i) u = guard.update(2.2f, 0.01f);
  TEST_ASSERT_TRUE(u.trip);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, u.current_scale);
  guard.reset();
  TEST_ASSERT_FALSE(guard.tripped());
}

void test_thermal_i2t_recovers_after_cooling() {
  sl_ctrl::ThermalI2tGuard guard;
  sl_ctrl::ThermalUpdate u;
  for (int i = 0; i < 8000 && !u.trip; ++i) u = guard.update(2.2f, 0.01f);
  TEST_ASSERT_TRUE(u.trip);
  TEST_ASSERT_TRUE(guard.tripped());
  // Motor is disabled on trip: zero current lets the model cool below the warn threshold.
  for (int i = 0; i < 6000 && guard.tripped(); ++i) u = guard.update(0.0f, 0.01f);
  TEST_ASSERT_FALSE(guard.tripped());
  TEST_ASSERT_FALSE(u.trip);
  TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, u.current_scale);
}

void test_sl_protocol_roundtrip_and_stream() {
  uint8_t buf[sl_proto::kMaxFrameSize];
  sl_proto::DualVelCommand cmd{325, -450, static_cast<uint8_t>(sl_proto::kCmdDualVelArm | sl_proto::kCmdDualVelSync)};
  const size_t n = sl_proto::EncodeDualVel(buf, sizeof(buf), 0x2A, cmd);
  TEST_ASSERT_EQUAL_UINT(sl_proto::FrameSize(sl_proto::kCmdDualVel), n);
  TEST_ASSERT_EQUAL_UINT8(0xAA, buf[0]);
  TEST_ASSERT_EQUAL_UINT8(0x55, buf[1]);
  TEST_ASSERT_TRUE(sl_proto::CheckChecksum(buf, n));
  sl_proto::Frame f;
  TEST_ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  TEST_ASSERT_EQUAL_UINT8(0x2A, f.seq);
  sl_proto::DualVelCommand decoded;
  TEST_ASSERT_TRUE(sl_proto::DecodeDualVel(f, &decoded));
  TEST_ASSERT_EQUAL_INT16(325, decoded.m0_rps_x100);
  TEST_ASSERT_EQUAL_INT16(-450, decoded.m1_rps_x100);

  sl_proto::DualStateFeedback fb;
  fb.m0.wheel_mrad = 12345;
  fb.m0.vel_rps_x100 = 600;
  fb.m0.iq_ma = 850;
  fb.m0.id_ma = -220;
  fb.m0.st_flags = 3;
  fb.m1 = fb.m0;
  fb.vin_mv = 11800;
  fb.ibus_ma = 2400;
  fb.thermal_pct = 42;
  fb.fault_code = 0;
  fb.rx_crc_err = 0;
  const size_t sn = sl_proto::EncodeDualState(buf, sizeof(buf), 5, fb);
  TEST_ASSERT_EQUAL_UINT(sl_proto::FrameSize(sl_proto::kFbDualState), sn);
  sl_proto::DualStateFeedback out;
  TEST_ASSERT_TRUE(sl_proto::ParseFrame(buf, sn, &f));
  TEST_ASSERT_TRUE(sl_proto::DecodeDualState(f, &out));
  TEST_ASSERT_EQUAL_INT32(12345, out.m0.wheel_mrad);
  TEST_ASSERT_EQUAL_UINT16(11800, out.vin_mv);
  TEST_ASSERT_EQUAL_UINT8(42, out.thermal_pct);
  TEST_ASSERT_EQUAL_UINT16(2400, out.ibus_ma);

  const size_t vel_n = sl_proto::EncodeDualVel(buf, sizeof(buf), 0x2A, cmd);
  sl_proto::StreamDecoder dec;
  const uint8_t garbage[] = {0x00, 0xAA, 0x11, 0xAA};
  bool got = false;
  for (uint8_t b : garbage) got = dec.feedByte(b, &f) || got;
  for (size_t i = 0; i < vel_n; ++i) got = dec.feedByte(buf[i], &f) || got;
  TEST_ASSERT_TRUE(got);
  TEST_ASSERT_TRUE(sl_proto::DecodeDualVel(f, &decoded));
  TEST_ASSERT_EQUAL_INT16(325, decoded.m0_rps_x100);
}

void test_sl_protocol_fault_event_and_calib_ack() {
  uint8_t buf[sl_proto::kMaxFrameSize];
  sl_proto::FaultEvent ev{1, sl_proto::kFaultThermalI2t, 2200, 11200, 98765};
  size_t n = sl_proto::EncodeFaultEvent(buf, sizeof(buf), 9, ev);
  sl_proto::Frame f;
  TEST_ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  sl_proto::FaultEvent out;
  TEST_ASSERT_TRUE(sl_proto::DecodeFaultEvent(f, &out));
  TEST_ASSERT_EQUAL_UINT8(1, out.ch);
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kFaultThermalI2t, out.fault_code);
  TEST_ASSERT_EQUAL_UINT16(2200, out.peak_ma);
  TEST_ASSERT_EQUAL_UINT16(11200, out.vin_mv);
  TEST_ASSERT_EQUAL_UINT32(98765, out.uptime_ms);

  sl_proto::CalibAck ack{sl_proto::kCalibIdFlux, 0, 0, 3060, 200};
  n = sl_proto::EncodeCalibAck(buf, sizeof(buf), 10, ack);
  sl_proto::CalibAck aout;
  TEST_ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  TEST_ASSERT_TRUE(sl_proto::DecodeCalibAck(f, &aout));
  TEST_ASSERT_EQUAL_INT32(3060, aout.val0_x1000);
  TEST_ASSERT_EQUAL_INT32(200, aout.val1_x1000);
  n = sl_proto::EncodeCalib(buf, sizeof(buf), 11, sl_proto::kCalibCurrentSense, 0x02);
  TEST_ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  sl_proto::CalibOp op;
  uint8_t channelMask = 0;
  TEST_ASSERT_TRUE(sl_proto::DecodeCalib(f, &op, &channelMask));
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kCalibCurrentSense, op);
  TEST_ASSERT_EQUAL_UINT8(0x02, channelMask);
}

void test_state_machine_external_fault_latch_and_clear(void) {
  DriveStateMachine sm;
  sm.latchExternalFault();
  TEST_ASSERT_EQUAL(DriveState::FAULT, sm.state());
  TEST_ASSERT_EQUAL(FaultReason::EXTERNAL_FAULT, sm.fault());
  sm.clearFault();
  TEST_ASSERT_EQUAL(DriveState::IDLE, sm.state());
  TEST_ASSERT_EQUAL(FaultReason::NONE, sm.fault());
}

void test_phase1_fault_code_and_telemetry_helpers(void) {
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kFaultWatchdog,
                          sl_ctrl::faultCodeForReason(FaultReason::STARTUP_TIMEOUT));
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kFaultStall,
                          sl_ctrl::faultCodeForReason(FaultReason::STALL_MAX_RESYNC));
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kFaultExternal,
                          sl_ctrl::faultCodeForReason(FaultReason::EXTERNAL_FAULT));

  TEST_ASSERT_TRUE(sl_proto::calibrationMaskIncludes(0x01, 0));
  TEST_ASSERT_FALSE(sl_proto::calibrationMaskIncludes(0x01, 1));
  TEST_ASSERT_FALSE(sl_proto::calibrationMaskIncludes(0x02, 0));
  TEST_ASSERT_TRUE(sl_proto::calibrationMaskIncludes(0x02, 1));
  TEST_ASSERT_FALSE(sl_proto::calibrationMaskIncludes(0x00, 0));
  TEST_ASSERT_FALSE(sl_proto::calibrationMaskIncludes(0x03, 2));

  TEST_ASSERT_EQUAL_UINT16(0, sl_proto::ampsToMilliampsSaturated(-1.0f));
  TEST_ASSERT_EQUAL_UINT16(0, sl_proto::ampsToMilliampsSaturated(std::nanf("")));
  TEST_ASSERT_EQUAL_UINT16(2350, sl_proto::ampsToMilliampsSaturated(2.35f));
  TEST_ASSERT_EQUAL_UINT16(65535, sl_proto::ampsToMilliampsSaturated(70.0f));
  TEST_ASSERT_EQUAL_UINT16(11600, sl_proto::scaledToMilliSaturated(11.6f));

  // C-10: M1 current is added to M0's ibus_ma, saturating at the protocol limit.
  TEST_ASSERT_EQUAL_UINT16(3600, sl_proto::addChannelCurrentMilliamps(2400, 1.2f));
  TEST_ASSERT_EQUAL_UINT16(65535, sl_proto::addChannelCurrentMilliamps(65000, 1.0f));
  sl_proto::CalibAck failed{sl_proto::kCalibStep2, 1, 1, 0, 0};
  uint8_t buf[sl_proto::kMaxFrameSize];
  const size_t n = sl_proto::EncodeCalibAck(buf, sizeof(buf), 12, failed);
  sl_proto::Frame f;
  sl_proto::CalibAck decoded;
  TEST_ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  TEST_ASSERT_TRUE(sl_proto::DecodeCalibAck(f, &decoded));
  TEST_ASSERT_EQUAL_UINT8(sl_proto::kCalibStep2, decoded.op);
  TEST_ASSERT_EQUAL_UINT8(1, decoded.ch);
  TEST_ASSERT_EQUAL_UINT8(1, decoded.status);
}

namespace {

sl_ctrl::As5600TrackerConfig encoderTestConfig() {
  sl_ctrl::As5600TrackerConfig cfg{};
  cfg.alpha = sl_cfg::kAs5600Alpha;
  cfg.beta = sl_cfg::kAs5600Beta;
  cfg.max_counts_per_s = sl_cfg::kAs5600MaxTrackCountsPerSec;
  cfg.delta_slack_counts = sl_cfg::kAs5600TrackSlackCounts;
  cfg.residual_gate_rad = sl_cfg::kAs5600ResidualGateRad;
  return cfg;
}

}  // namespace

void test_as5600_byte_validation_and_shortest_delta() {
  TEST_ASSERT_TRUE(sl_ctrl::as5600BytesValid(0x00, 0x00));
  TEST_ASSERT_TRUE(sl_ctrl::as5600BytesValid(0x0F, 0xFF));
  TEST_ASSERT_FALSE(sl_ctrl::as5600BytesValid(0x10, 0x00));
  TEST_ASSERT_FALSE(sl_ctrl::as5600BytesValid(0xFF, 0xFF));

  TEST_ASSERT_EQUAL_INT16(1, sl_ctrl::as5600ShortestDeltaCounts(4095, 0));
  TEST_ASSERT_EQUAL_INT16(-1, sl_ctrl::as5600ShortestDeltaCounts(0, 4095));
  TEST_ASSERT_EQUAL_INT16(-240, sl_ctrl::as5600ShortestDeltaCounts(100, 3956));
  TEST_ASSERT_EQUAL_INT16(25, sl_ctrl::as5600ShortestDeltaCounts(100, 125));
  TEST_ASSERT_EQUAL_INT16(-25, sl_ctrl::as5600ShortestDeltaCounts(125, 100));
}

void test_as5600_consistent_sample_selection() {
  const uint16_t exact[2] = {1234, 1234};
  TEST_ASSERT_EQUAL_INT(1, sl_ctrl::findConsistentAngleSample(exact, 2, 4));

  const uint16_t within_tol[2] = {4095, 2};
  TEST_ASSERT_EQUAL_INT(1, sl_ctrl::findConsistentAngleSample(within_tol, 2, 4));

  const uint16_t majority[3] = {1000, 1400, 1001};
  TEST_ASSERT_EQUAL_INT(2, sl_ctrl::findConsistentAngleSample(majority, 3, 4));

  const uint16_t none[3] = {1000, 1400, 2000};
  TEST_ASSERT_EQUAL_INT(-1, sl_ctrl::findConsistentAngleSample(none, 3, 4));

  const uint16_t single[1] = {1000};
  TEST_ASSERT_EQUAL_INT(-1, sl_ctrl::findConsistentAngleSample(single, 1, 4));
}

void test_as5600_tracker_tracks_rotation_across_wrap() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(4090, 0);

  uint16_t raw = 4090;
  for (int k = 0; k < 20; ++k) {
    raw = static_cast<uint16_t>((raw + 15) & 0x0FFF);
    const sl_ctrl::As5600Sample s = tracker.update(raw, static_cast<uint32_t>((k + 1) * 10));
    TEST_ASSERT_TRUE(s.accepted);
    TEST_ASSERT_FALSE(s.rejected_delta);
    TEST_ASSERT_FALSE(s.rejected_residual);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 20.0f * 15.0f * lsb, tracker.angleRad());
  TEST_ASSERT_TRUE(tracker.velocityRadS() > 1.5f);
  TEST_ASSERT_EQUAL_HEX16(raw, tracker.rawCounts());
}

void test_as5600_tracker_rejects_noise_jump_without_turn_loss() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(100, 0);
  TEST_ASSERT_TRUE(tracker.update(110, 10).accepted);

  const float angle_before = tracker.angleRad();
  const float vel_before = tracker.velocityRadS();
  const sl_ctrl::As5600Sample jump = tracker.update(3956, 20);
  TEST_ASSERT_FALSE(jump.accepted);
  TEST_ASSERT_TRUE(jump.rejected_delta);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, angle_before, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, vel_before, tracker.velocityRadS());

  TEST_ASSERT_TRUE(tracker.update(120, 30).accepted);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 20.0f * lsb, tracker.angleRad());
}

void test_as5600_tracker_residual_gate_rejects_within_speed_spike() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  tracker.seed(100, 0);
  TEST_ASSERT_TRUE(tracker.update(105, 10).accepted);

  const float angle_before = tracker.angleRad();
  const float vel_before = tracker.velocityRadS();
  const sl_ctrl::As5600Sample spike = tracker.update(185, 20);
  TEST_ASSERT_FALSE(spike.accepted);
  TEST_ASSERT_TRUE(spike.rejected_residual);
  TEST_ASSERT_FALSE(spike.rejected_delta);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, angle_before, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, vel_before, tracker.velocityRadS());

  TEST_ASSERT_TRUE(tracker.update(115, 30).accepted);
}

void test_as5600_tracker_reseed_resets_velocity_and_skips_gates() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(100, 0);
  for (int k = 1; k <= 5; ++k) {
    TEST_ASSERT_TRUE(tracker.update(static_cast<uint16_t>(100 + k * 15),
                                    static_cast<uint32_t>(k * 10))
                         .accepted);
  }
  TEST_ASSERT_TRUE(tracker.velocityRadS() > 1.0f);
  const float angle_before = tracker.angleRad();

  const sl_ctrl::As5600Sample r = tracker.reseed(2000, 60);
  TEST_ASSERT_TRUE(r.accepted);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, r.velocity_rad_s);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.velocityRadS());
  TEST_ASSERT_FLOAT_WITHIN(0.002f, angle_before + 1825.0f * lsb, tracker.angleRad());
  TEST_ASSERT_TRUE(tracker.update(2015, 70).accepted);
}

void test_as5600_tracker_accepts_step_to_operating_max_wheel_speed() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(0, 0);
  uint16_t raw = 0;
  for (int k = 1; k <= 15; ++k) {
    raw = static_cast<uint16_t>((raw + 25) & 0x0FFF);
    const sl_ctrl::As5600Sample s = tracker.update(raw, static_cast<uint32_t>(k * 10));
    TEST_ASSERT_TRUE(s.accepted);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.25f, 25.0f * lsb / 0.01f, tracker.velocityRadS());
}

void test_as5600_tracker_skips_missed_tick_at_operating_max() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(0, 0);
  uint16_t raw = 0;
  uint32_t t = 0;
  for (int k = 1; k <= 2; ++k) {
    raw = static_cast<uint16_t>(raw + 25);
    t += 10;
    TEST_ASSERT_TRUE(tracker.update(raw, t).accepted);
  }
  t += 20;
  raw = static_cast<uint16_t>(raw + 50);
  const sl_ctrl::As5600Sample s = tracker.update(raw, t);
  TEST_ASSERT_TRUE(s.accepted);
  TEST_ASSERT_FALSE(s.rejected_delta);
  TEST_ASSERT_FALSE(s.rejected_residual);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, static_cast<float>(raw) * lsb, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 25.0f * lsb / 0.01f, tracker.velocityRadS());
  raw = static_cast<uint16_t>(raw + 25);
  t += 10;
  TEST_ASSERT_TRUE(tracker.update(raw, t).accepted);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, static_cast<float>(raw) * lsb, tracker.angleRad());
}

void test_as5600_tracker_rejects_noise_then_recovers_at_operating_speed() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(0, 0);
  uint16_t raw = 0;
  uint32_t t = 0;
  for (int k = 1; k <= 5; ++k) {
    raw = static_cast<uint16_t>(raw + 25);
    t += 10;
    TEST_ASSERT_TRUE(tracker.update(raw, t).accepted);
  }
  const float angle_before = tracker.angleRad();
  const uint16_t noisy = static_cast<uint16_t>((raw + 500) & 0x0FFF);
  const sl_ctrl::As5600Sample jump = tracker.update(noisy, t + 10);
  TEST_ASSERT_FALSE(jump.accepted);
  TEST_ASSERT_TRUE(jump.rejected_delta);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, angle_before, tracker.angleRad());
  raw = static_cast<uint16_t>(raw + 50);
  t += 20;
  const sl_ctrl::As5600Sample rec = tracker.update(raw, t);
  TEST_ASSERT_TRUE(rec.accepted);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, static_cast<float>(raw) * lsb, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 25.0f * lsb / 0.01f, tracker.velocityRadS());
}

void test_as5600_tracker_reseed_and_reset_odometry_recapture_at_max_speed() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  const float expected_vel = 82.0f * lsb / 0.01f;
  tracker.seed(0, 0);
  tracker.reseed(0, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.velocityRadS());
  uint16_t raw = 82;
  uint32_t t = 110;
  const sl_ctrl::As5600Sample s1 = tracker.update(raw, t);
  TEST_ASSERT_TRUE(s1.accepted);
  raw = 164;
  t = 120;
  TEST_ASSERT_TRUE(tracker.update(raw, t).accepted);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, expected_vel, tracker.velocityRadS());
  tracker.resetOdometry(t);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.velocityRadS());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.angleRad());
  raw = 246;
  t = 130;
  const sl_ctrl::As5600Sample s3 = tracker.update(raw, t);
  TEST_ASSERT_TRUE(s3.accepted);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 82.0f * lsb, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, expected_vel, tracker.velocityRadS());
}

void test_as5600_tracker_handles_operating_max_reversal() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(0, 0);
  uint16_t raw = 0;
  uint32_t t = 0;
  for (int k = 1; k <= 6; ++k) {
    raw = static_cast<uint16_t>(raw + 25);
    t += 10;
    TEST_ASSERT_TRUE(tracker.update(raw, t).accepted);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 150.0f * lsb, tracker.angleRad());
  for (int k = 1; k <= 6; ++k) {
    raw = static_cast<uint16_t>(raw - 25);
    t += 10;
    TEST_ASSERT_TRUE(tracker.update(raw, t).accepted);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.0f, tracker.angleRad());
}

void test_as5600_tracker_clear_velocity_preserves_angle() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  tracker.seed(0, 0);
  for (int k = 1; k <= 4; ++k) {
    TEST_ASSERT_TRUE(tracker.update(static_cast<uint16_t>(k * 25), static_cast<uint32_t>(k * 10)).accepted);
  }
  const float angle = tracker.angleRad();
  TEST_ASSERT_TRUE(tracker.velocityRadS() > 1.0f);
  tracker.clearVelocity();
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, angle, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.velocityRadS());
}

void test_as5600_tracker_invert_and_odometry_reset() {
  sl_ctrl::As5600Tracker tracker(encoderTestConfig());
  const float lsb = 6.28318530718f / 4096.0f;
  tracker.seed(1000, 0);
  TEST_ASSERT_TRUE(tracker.update(1010, 10).accepted);

  const float angle_pos = tracker.angleRad();
  const float vel_pos = tracker.velocityRadS();
  tracker.setInvert(true);
  TEST_ASSERT_TRUE(tracker.invert());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -angle_pos, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -vel_pos, tracker.velocityRadS());

  tracker.resetOdometry(20);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.velocityRadS());

  const sl_ctrl::As5600Sample s = tracker.update(1020, 30);
  TEST_ASSERT_TRUE(s.accepted);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, -10.0f * lsb, tracker.angleRad());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, -10.0f * lsb / 0.01f, tracker.velocityRadS());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_plan_a_startup_handoff_to_closed_loop);
  RUN_TEST(test_plan_a_handoff_blocked_by_bad_phase_or_jitter);
  RUN_TEST(test_plan_a_soft_fallback_on_load_speed_drop);
  RUN_TEST(test_plan_a_stall_resync_and_fault_latch);
  RUN_TEST(test_plan_b_slew_rate_and_outer_pi_trim);
  RUN_TEST(test_plan_a_low_speed_stays_openloop_and_boosts_dynamically);
  RUN_TEST(test_power_cap_12v_6a_and_vin_foldback);
  RUN_TEST(test_decel_slew_is_gentler_than_accel);
  RUN_TEST(test_handoff_current_ff_forward_and_reverse);
  RUN_TEST(test_reversal_grace_suppresses_backlash_false_stall);
  RUN_TEST(test_slow_observer_lock_warning_after_15s);
  RUN_TEST(test_active_flux_ortega_tracks_salient_ipmsm_with_deadtime);
  RUN_TEST(test_active_power_damper_zero_dc_and_negative_ac_feedback);
  RUN_TEST(test_decoupling_feedforward_signs_and_clamping);
  RUN_TEST(test_alpha_beta_filter_tracks_constant_wheel_velocity);
  RUN_TEST(test_adaptive_if_current_preempts_on_high_power);
  RUN_TEST(test_pulse_ipd_recovers_salient_angle_and_polarity);
  RUN_TEST(test_ovp_regen_foldback_curve);
  RUN_TEST(test_clamp_and_state_machine_reject_nan_inf);
  RUN_TEST(test_effective_current_limit_low_request_and_nan_vin);
  RUN_TEST(test_plan_a_reverse_handoff_to_closed_loop);
  RUN_TEST(test_resync_count_resets_after_clean_run);
  RUN_TEST(test_active_power_damper_reverse_sign_convention);
  RUN_TEST(test_active_flux_ortega_stable_at_high_gain_and_large_dt);
  RUN_TEST(test_ovp_regen_foldback_non_finite_fails_safe);
  RUN_TEST(test_peak_phase_current_normal_and_non_finite_fails_safe);
  RUN_TEST(test_sl_leaky_debounce_rollover_backwards_and_extremes);
  RUN_TEST(test_active_power_damper_and_alpha_beta_resist_non_finite_and_overflow);
  RUN_TEST(test_adaptive_if_current_handles_nan_and_negative_idle);
  RUN_TEST(test_observer_sanitizes_bad_params_and_resists_huge_currents);
  RUN_TEST(test_state_machine_nan_wheel_and_v_dq_and_backwards_dt);
  RUN_TEST(test_mtpa_computes_negative_id_and_respects_current_circle);
  RUN_TEST(test_deadtime_dq_comp_matches_clarke_park_sign_and_bounds);
  RUN_TEST(test_dual_feedback_speed_controller_tracks_as5600_and_anti_windups);
  RUN_TEST(test_two_point_flux_and_deadtime_identification);
  RUN_TEST(test_observer_vin_scale_compensates_supply_sag);
  RUN_TEST(test_handoff_gated_by_flux_norm_and_as5600_speed_match);
  RUN_TEST(test_preemptive_desync_guard_falls_back_before_oc);
  RUN_TEST(test_low_speed_if_slip_slowback_reduces_frequency);
  RUN_TEST(test_power_profiles_enforce_hardware_limits);
  RUN_TEST(test_thermal_i2t_derates_then_trips);
  RUN_TEST(test_stream_decoder_recovers_from_stray_header);
  RUN_TEST(test_thermal_i2t_recovers_after_cooling);
  RUN_TEST(test_sl_protocol_roundtrip_and_stream);
  RUN_TEST(test_sl_protocol_fault_event_and_calib_ack);
  RUN_TEST(test_state_machine_external_fault_latch_and_clear);
  RUN_TEST(test_phase1_fault_code_and_telemetry_helpers);
  RUN_TEST(test_as5600_byte_validation_and_shortest_delta);
  RUN_TEST(test_as5600_consistent_sample_selection);
  RUN_TEST(test_as5600_tracker_tracks_rotation_across_wrap);
  RUN_TEST(test_as5600_tracker_rejects_noise_jump_without_turn_loss);
  RUN_TEST(test_as5600_tracker_residual_gate_rejects_within_speed_spike);
  RUN_TEST(test_as5600_tracker_reseed_resets_velocity_and_skips_gates);
  RUN_TEST(test_as5600_tracker_accepts_step_to_operating_max_wheel_speed);
  RUN_TEST(test_as5600_tracker_skips_missed_tick_at_operating_max);
  RUN_TEST(test_as5600_tracker_rejects_noise_then_recovers_at_operating_speed);
  RUN_TEST(test_as5600_tracker_reseed_and_reset_odometry_recapture_at_max_speed);
  RUN_TEST(test_as5600_tracker_handles_operating_max_reversal);
  RUN_TEST(test_as5600_tracker_clear_velocity_preserves_angle);
  RUN_TEST(test_as5600_tracker_invert_and_odometry_reset);
  return UNITY_END();
}
