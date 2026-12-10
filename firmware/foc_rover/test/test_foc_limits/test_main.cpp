#include <unity.h>

#include <cmath>

#include "foc_limits.h"

namespace {

void test_current_limit_validation() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, foc::kCurrentLimitDefault);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, foc::kCurrentLimitMax);
  TEST_ASSERT_FALSE(foc::validCurrentLimit(0.0f));
  TEST_ASSERT_FALSE(foc::validCurrentLimit(-1.0f));
  TEST_ASSERT_FALSE(foc::validCurrentLimit(foc::kCurrentLimitMin - 0.01f));
  TEST_ASSERT_TRUE(foc::validCurrentLimit(foc::kCurrentLimitMin));
  TEST_ASSERT_TRUE(foc::validCurrentLimit(0.1f));
  TEST_ASSERT_TRUE(foc::validCurrentLimit(foc::kCurrentLimitMax));
  TEST_ASSERT_FALSE(foc::validCurrentLimit(foc::kCurrentLimitMax + 0.01f));
  TEST_ASSERT_FALSE(foc::validCurrentLimit(NAN));
  TEST_ASSERT_FALSE(foc::validCurrentLimit(INFINITY));
}

void test_align_voltage_validation() {
  TEST_ASSERT_FALSE(foc::validAlignVoltage(0.0f));
  TEST_ASSERT_FALSE(foc::validAlignVoltage(foc::kAlignVoltageMin - 0.01f));
  TEST_ASSERT_TRUE(foc::validAlignVoltage(foc::kAlignVoltageMin));
  TEST_ASSERT_TRUE(foc::validAlignVoltage(0.30f));
  TEST_ASSERT_TRUE(foc::validAlignVoltage(foc::kAlignVoltageMax));
  TEST_ASSERT_FALSE(foc::validAlignVoltage(foc::kAlignVoltageMax + 0.01f));
  TEST_ASSERT_FALSE(foc::validAlignVoltage(NAN));
}

void test_open_loop_voltage_clamp() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, foc::kOpenLoopVoltageMin,
                           foc::clampOpenLoopVoltage(0.02f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.30f, foc::clampOpenLoopVoltage(0.30f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, foc::kOpenLoopVoltageMax,
                           foc::clampOpenLoopVoltage(2.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, foc::kOpenLoopVoltageMin,
                           foc::clampOpenLoopVoltage(NAN));
}

void test_speed_clamp() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.0f, foc::kClosedLoopMaxRps);
  constexpr float limit = foc::kOpenLoopMaxRps;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, limit, foc::clampSpeedRps(1e9f, limit));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -limit, foc::clampSpeedRps(-1e9f, limit));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.0f, foc::clampSpeedRps(2.0f, limit));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, foc::clampSpeedRps(NAN, limit));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, foc::kClosedLoopMaxRps,
                           foc::clampSpeedRps(20.0f, foc::kClosedLoopMaxRps));
}

void test_safe_voltage_limit() {
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, foc::kSafeVoltageBaseV, foc::safeVoltageLimit(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, foc::kSafeVoltageBaseV, foc::safeVoltageLimit(NAN));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.7f, foc::safeVoltageLimit(6.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.7f, foc::safeVoltageLimit(-6.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, foc::kSafeVoltageMaxV, foc::safeVoltageLimit(12.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, foc::kSafeVoltageMaxV, foc::safeVoltageLimit(100.0f));
}

void test_angle_clamp() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, foc::kMaxAngleRad,
                           foc::clampAngleRad(1e9f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -foc::kMaxAngleRad,
                           foc::clampAngleRad(-1e9f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, foc::clampAngleRad(1.5f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, foc::clampAngleRad(NAN));
}

void test_pole_pair_validation() {
  TEST_ASSERT_FALSE(foc::validPolePairs(0));
  TEST_ASSERT_TRUE(foc::validPolePairs(1));
  TEST_ASSERT_TRUE(foc::validPolePairs(21));
  TEST_ASSERT_TRUE(foc::validPolePairs(foc::kMaxPolePairs));
  TEST_ASSERT_FALSE(foc::validPolePairs(foc::kMaxPolePairs + 1));
}

void test_pole_pair_arg_validation() {
  TEST_ASSERT_FALSE(foc::validPolePairsArg(0.0f));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(-1.0f));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(0.5f));
  TEST_ASSERT_TRUE(foc::validPolePairsArg(1.0f));
  TEST_ASSERT_TRUE(foc::validPolePairsArg(20.0f));
  TEST_ASSERT_TRUE(foc::validPolePairsArg(50.0f));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(51.0f));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(1e10f));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(-1e10f));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(NAN));
  TEST_ASSERT_FALSE(foc::validPolePairsArg(INFINITY));
}

void test_cooldown_wraps_at_49_days() {
  bool active = true;
  TEST_ASSERT_TRUE(foc::cooldownActive(active, 0xFFFFFF80u, 0xFFFFFF00u, 0x200u));
  TEST_ASSERT_TRUE(active);
  TEST_ASSERT_TRUE(foc::cooldownActive(active, 0x50u, 0xFFFFFF00u, 0x200u));
  TEST_ASSERT_TRUE(active);
  TEST_ASSERT_FALSE(foc::cooldownActive(active, 0x100u, 0xFFFFFF00u, 0x200u));
  TEST_ASSERT_FALSE(active);
  // Once cleared (or never armed), half-rollover at 24.85 days must never reactivate it.
  TEST_ASSERT_FALSE(foc::cooldownActive(active, 0x80000001u, 0u, 0x200u));
}

void test_timeout_wraps_at_49_days() {
  TEST_ASSERT_TRUE(foc::timeoutElapsed(0x10u, 0xFFFFFF00u, 100u));
  TEST_ASSERT_FALSE(foc::timeoutElapsed(0xFFFFFF50u, 0xFFFFFF00u, 100u));
  TEST_ASSERT_FALSE(foc::timeoutElapsed(0x100u, 0x100u, 100u));
}

void test_clarke_phase_current_amps() {
  // Balanced 3-phase at theta=0: ia = I, ib = -I/2 -> clarke == I
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f, foc::clarkePhaseCurrentAmps(4.0f, -2.0f));
  // At 30 deg: ia = sqrt(3)/2*I, ib = 0 -> clarke == I
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f,
                           foc::clarkePhaseCurrentAmps(4.0f * 0.8660254f, 0.0f));
  TEST_ASSERT_FALSE(std::isfinite(foc::clarkePhaseCurrentAmps(NAN, 1.0f)));
}

void test_leaky_debounce() {
  foc::LeakyDebounce db;
  TEST_ASSERT_FALSE(db.update(100, true, 10));
  TEST_ASSERT_FALSE(db.update(106, true, 10));
  TEST_ASSERT_FALSE(db.update(107, false, 10));  // accum: 6 -> 5
  TEST_ASSERT_FALSE(db.update(111, true, 10));   // accum: 5 -> 9
  TEST_ASSERT_TRUE(db.update(112, true, 10));    // accum: 9 -> 10 (trip)
  db.reset();
  TEST_ASSERT_FALSE(db.update(200, false, 10));
}

void test_leaky_debounce_rollover_and_backwards_and_extremes() {
  foc::LeakyDebounce db;
  // Rollover across uint32_t wraparound.
  TEST_ASSERT_FALSE(db.update(0xFFFFFFFCu, true, 10));
  TEST_ASSERT_FALSE(db.update(0x00000001u, true, 10));  // +5 ms
  // Backwards timestamp jump must NOT inject +100 ms false trip.
  TEST_ASSERT_FALSE(db.update(0xFFFFFF00u, true, 10));
  TEST_ASSERT_EQUAL_UINT32(5u, db.accum_ms);
  // Resuming forward completes the remaining 5 ms cleanly.
  TEST_ASSERT_TRUE(db.update(0xFFFFFF05u, true, 10));

  // trip_ms == 0 trips immediately when active.
  db.reset();
  TEST_ASSERT_TRUE(db.update(100, true, 0));
  db.reset();
  TEST_ASSERT_FALSE(db.update(100, false, 0));

  // Near-UINT32_MAX trip_ms must not overflow uint32_t.
  db.reset();
  TEST_ASSERT_FALSE(db.update(0, true, 0xFFFFFFFFu));
  TEST_ASSERT_FALSE(db.update(50, true, 0xFFFFFFFFu));
  TEST_ASSERT_EQUAL_UINT32(50u, db.accum_ms);
}

void test_speed_clamp_invalid_limit_and_clarke_overflow() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, foc::clampSpeedRps(5.0f, -1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, foc::clampSpeedRps(5.0f, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, foc::clampSpeedRps(5.0f, NAN));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, foc::clampSpeedRps(5.0f, INFINITY));
  TEST_ASSERT_FALSE(std::isfinite(foc::clarkePhaseCurrentAmps(1.0e25f, 1.0e25f)));
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_current_limit_validation);
  RUN_TEST(test_align_voltage_validation);
  RUN_TEST(test_open_loop_voltage_clamp);
  RUN_TEST(test_speed_clamp);
  RUN_TEST(test_safe_voltage_limit);
  RUN_TEST(test_angle_clamp);
  RUN_TEST(test_pole_pair_validation);
  RUN_TEST(test_pole_pair_arg_validation);
  RUN_TEST(test_cooldown_wraps_at_49_days);
  RUN_TEST(test_timeout_wraps_at_49_days);
  RUN_TEST(test_clarke_phase_current_amps);
  RUN_TEST(test_leaky_debounce);
  RUN_TEST(test_leaky_debounce_rollover_and_backwards_and_extremes);
  RUN_TEST(test_speed_clamp_invalid_limit_and_clarke_overflow);
  return UNITY_END();
}
