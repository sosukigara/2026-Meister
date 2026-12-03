#include <unity.h>

#include "sl_config.h"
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

  // Heavy obstacle load drags wheel speed below kFallbackWheelMinRadS (0.78 rad/s).
  in.wheel_meas_rad_s = 0.50f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  in.now_ms += sl_cfg::kFallbackHoldMs;
  out = sm.step(in);
  // Must fall back smoothly to OPENLOOP_RAMP (I/f), NOT dead-stop in ALIGN_LOCK.
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  TEST_ASSERT_TRUE(out.soft_fallback_triggered);
  TEST_ASSERT_FALSE(out.closed_loop);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.50f * sl_cfg::kGearRatio, out.motor_target_rad_s);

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
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f * sl_cfg::kVinFoldbackMinScale, sag);
}

void test_decel_slew_is_gentler_than_accel() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = false;
  in.cmd_motor_rad_s = 30.0f;
  in.now_ms = 0;
  sm.step(in);
  for (int i = 1; i <= 25; ++i) {
    in.now_ms = static_cast<uint32_t>(i * 20);
    sm.step(in);
  }
  // Drop command sharply to 2.0 rad/s: one 20 ms step should decelerate by kDecelSlewRadS2 * 0.02 = 0.70 rad/s.
  in.cmd_motor_rad_s = 2.0f;
  in.now_ms += 20;
  const StateOutput before = sm.step(in);
  in.now_ms += 20;
  const StateOutput after = sm.step(in);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, sl_cfg::kDecelSlewRadS2 * 0.02f,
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
  return UNITY_END();
}
