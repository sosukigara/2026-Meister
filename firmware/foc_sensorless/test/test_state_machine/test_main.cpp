#include <unity.h>

#include "sl_config.h"
#include "sl_state_machine.h"

using sl_ctrl::DriveState;
using sl_ctrl::DriveStateMachine;
using sl_ctrl::FaultReason;
using sl_ctrl::StateInput;
using sl_ctrl::StateOutput;

void test_plan_a_startup_handoff_to_closed_loop() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.cmd_motor_rad_s = 30.0f;

  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::ALIGN_LOCK, out.state);
  TEST_ASSERT_TRUE(out.motor_enabled);
  TEST_ASSERT_FALSE(out.closed_loop);

  in.now_ms = sl_cfg::kAlignLockMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  TEST_ASSERT_FALSE(out.closed_loop);

  // Observer velocity crosses stable threshold and holds for kHandoffHoldMs.
  in.observer_rad_s = sl_cfg::kHandoffObsStableRadS + 4.0f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  in.now_ms += sl_cfg::kHandoffHoldMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
  TEST_ASSERT_TRUE(out.closed_loop);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.0f, out.motor_target_rad_s);
}

void test_plan_a_stall_resync_and_fault_latch() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.outer_loop_enabled = true;
  in.as5600_ok = true;
  in.cmd_motor_rad_s = 30.0f;  // 1.5 rad/s wheel
  in.observer_rad_s = 25.0f;
  in.wheel_meas_rad_s = 1.5f;

  // Reach CLOSEDLOOP_OBSERVER.
  in.now_ms = 0;
  sm.step(in);
  in.now_ms = sl_cfg::kAlignLockMs;
  sm.step(in);
  in.now_ms += 20;
  sm.step(in);
  in.now_ms += sl_cfg::kHandoffHoldMs;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);

  // Wheel stalls (0 rad/s) while commanded 1.5 rad/s -> resyncs up to kMaxResyncAttempts then FAULT.
  in.wheel_meas_rad_s = 0.0f;
  for (uint8_t attempt = 1; attempt <= sl_cfg::kMaxResyncAttempts; ++attempt) {
    in.now_ms += 20;
    sm.step(in);
    in.now_ms += sl_cfg::kStallDetectMs;
    out = sm.step(in);
    TEST_ASSERT_TRUE(out.resync_triggered);
    TEST_ASSERT_EQUAL(DriveState::ALIGN_LOCK, out.state);
    TEST_ASSERT_EQUAL_UINT8(attempt, out.resync_count);

    // Re-enter closed loop for next stall check.
    in.now_ms += sl_cfg::kAlignLockMs;
    sm.step(in);
    in.now_ms += 20;
    sm.step(in);
    in.now_ms += sl_cfg::kHandoffHoldMs;
    out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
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
  in.wheel_meas_rad_s = 0.5f;  // lagging behind -> positive trim

  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_GUIDED, out.state);
  TEST_ASSERT_FALSE(out.closed_loop);
  TEST_ASSERT_TRUE(out.outer_trim_rad_s > 0.0f);
  // Slew rate limits first 20ms step to kStartupAccelRadS2 * 0.02 s.
  TEST_ASSERT_FLOAT_WITHIN(0.05f, sl_cfg::kStartupAccelRadS2 * 0.02f, out.motor_target_rad_s);
}

void test_plan_a_low_speed_stays_openloop_without_chatter_or_timeout() {
  DriveStateMachine sm;
  StateInput in;
  in.use_observer = true;
  in.cmd_motor_rad_s = 5.0f;  // Below kClosedLoopMinRadS (8.0 rad/s)
  in.observer_rad_s = sl_cfg::kHandoffObsStableRadS + 5.0f;

  in.now_ms = 0;
  StateOutput out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::ALIGN_LOCK, out.state);

  in.now_ms = sl_cfg::kAlignLockMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);

  // Run well past kStartupTimeoutMs: must remain in OPENLOOP_RAMP at 5.0 rad/s, never chatter or fault.
  for (int i = 0; i < 250; ++i) {
    in.now_ms += 20;
    out = sm.step(in);
    TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
    TEST_ASSERT_FALSE(out.closed_loop);
    TEST_ASSERT_FALSE(out.state_changed);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 5.0f, out.motor_target_rad_s);

  // Raising command into closed-loop range transitions cleanly after kHandoffHoldMs.
  in.cmd_motor_rad_s = 25.0f;
  in.now_ms += 20;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::OPENLOOP_RAMP, out.state);
  in.now_ms += sl_cfg::kHandoffHoldMs;
  out = sm.step(in);
  TEST_ASSERT_EQUAL(DriveState::CLOSEDLOOP_OBSERVER, out.state);
  TEST_ASSERT_TRUE(out.closed_loop);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_plan_a_startup_handoff_to_closed_loop);
  RUN_TEST(test_plan_a_stall_resync_and_fault_latch);
  RUN_TEST(test_plan_b_slew_rate_and_outer_pi_trim);
  RUN_TEST(test_plan_a_low_speed_stays_openloop_without_chatter_or_timeout);
  return UNITY_END();
}
