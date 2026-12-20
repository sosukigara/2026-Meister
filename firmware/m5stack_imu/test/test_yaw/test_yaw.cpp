#include <unity.h>

#include <cmath>

#include "imu_yaw.h"

using namespace meister_imu;

namespace {

RawImu LevelRaw(float gz) {
  RawImu raw;
  raw.accel[2] = 1.0f;
  raw.gyro[2] = gz;
  raw.present = true;
  return raw;
}

}  // namespace

void test_integrates_constant_yaw_rate(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(10.0f), 1000);
  yaw.Update(LevelRaw(10.0f), 2000);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.0f, yaw.yaw_deg());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.0f, yaw.yaw_rate_deg());
}

void test_wraps_at_360_degrees(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(200.0f), 0);
  yaw.Update(LevelRaw(200.0f), 1000);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 200.0f, yaw.yaw_deg());
  yaw.Update(LevelRaw(200.0f), 2000);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 40.0f, yaw.yaw_deg());
}

void test_subtracts_gyro_bias(void) {
  const float bias[3] = {0.0f, 0.0f, 5.0f};
  YawTracker yaw;
  yaw.Reset();
  yaw.SetBias(bias);
  yaw.Update(LevelRaw(10.0f), 0);
  yaw.Update(LevelRaw(10.0f), 1000);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 5.0f, yaw.yaw_rate_deg());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 5.0f, yaw.yaw_deg());
}

void test_calibrates_bias_from_samples(void) {
  YawTracker yaw;
  yaw.Reset();
  const float a[3] = {0.0f, 0.0f, 2.0f};
  const float b[3] = {0.0f, 0.0f, 4.0f};
  const float c[3] = {0.0f, 0.0f, 6.0f};
  yaw.BiasSample(a);
  yaw.BiasSample(b);
  yaw.BiasSample(c);
  yaw.FinishBias();

  yaw.Update(LevelRaw(10.0f), 0);
  yaw.Update(LevelRaw(10.0f), 1000);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 6.0f, yaw.yaw_rate_deg());
}

void test_tilt_compensates_yaw_rate(void) {
  RawImu rolled;
  rolled.present = true;
  rolled.accel[0] = 0.0f;
  rolled.accel[1] = 1.0f;   // roll = +90 deg
  rolled.accel[2] = 0.0f;
  rolled.gyro[1] = 10.0f;   // body pitch rate maps to world yaw rate
  rolled.gyro[2] = 0.0f;

  YawTracker yaw;
  yaw.Reset();
  yaw.Update(rolled, 0);
  yaw.Update(rolled, 1000);

  TEST_ASSERT_FLOAT_WITHIN(0.2f, 10.0f, yaw.yaw_rate_deg());
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 10.0f, yaw.yaw_deg());
}

void test_ignores_stale_samples(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(10.0f), 0);
  yaw.Update(LevelRaw(10.0f), 1000);
  const float before = yaw.yaw_deg();

  RawImu stale = LevelRaw(100.0f);
  stale.present = false;
  yaw.Update(stale, 2000);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, before, yaw.yaw_deg());
}

void test_clamps_large_time_gap(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(100.0f), 1000);
  yaw.Update(LevelRaw(100.0f), 6000);  // 5 s gap clamped to 1 s

  TEST_ASSERT_TRUE(yaw.yaw_deg() <= 100.01f);
  TEST_ASSERT_TRUE(yaw.yaw_deg() >= 99.99f);
}

void test_stationary_does_not_accumulate_yaw(void) {
  YawTracker yaw;
  yaw.Reset();
  const RawImu noisy = LevelRaw(0.5f);
  yaw.Update(noisy, 0);
  yaw.Update(noisy, 1000);
  yaw.Update(noisy, 2000);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, yaw.yaw_deg());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, yaw.yaw_rate_deg());
}

void test_zupt_works_with_large_gyro_bias(void) {
  const float bias[3] = {0.0f, 0.0f, 3.5f};
  YawTracker yaw;
  yaw.Reset();
  yaw.SetBias(bias);
  const RawImu still_with_bias = LevelRaw(3.8f);  // 0.3 deg/s after bias subtraction
  yaw.Update(still_with_bias, 0);
  yaw.Update(still_with_bias, 1000);
  yaw.Update(still_with_bias, 2000);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, yaw.yaw_deg());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, yaw.yaw_rate_deg());
}

void test_trapezoidal_integration_is_accurate_on_ramp(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(0.0f), 0);
  for (uint32_t step = 1; step <= 100; ++step) {
    const float rate = 20.0f * (static_cast<float>(step) / 100.0f);
    yaw.Update(LevelRaw(rate), step * 10u);
  }
  TEST_ASSERT_TRUE(yaw.yaw_deg() > 9.3f && yaw.yaw_deg() < 10.3f);
}

void test_stationary_initializes_and_tracks_tilt(void) {
  RawImu tilted{};
  tilted.present = true;
  tilted.accel[1] = 0.5f;
  tilted.accel[2] = 0.8660254f;  // 30 deg roll, |a| == 1 G, gyro == 0 (still)

  YawTracker yaw;
  yaw.Reset();
  yaw.Update(tilted, 0);
  yaw.Update(tilted, 100);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.5236f, yaw.roll_rad());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, yaw.yaw_deg());
}

void test_backwards_timestamp_does_not_integrate(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(50.0f), 1000);
  yaw.Update(LevelRaw(50.0f), 2000);
  const float before = yaw.yaw_deg();

  // Backwards timestamp must be ignored instead of clamping dt to 1 s, and must not
  // corrupt the dt of the next valid sample (2.1 s - 2.0 s = 0.1 s -> +5 deg).
  yaw.Update(LevelRaw(50.0f), 1500);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, before, yaw.yaw_deg());
  yaw.Update(LevelRaw(50.0f), 2100);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, before + 5.0f, yaw.yaw_deg());
}

void test_negative_yaw_wraps_and_rejects_non_finite_bias(void) {
  YawTracker yaw;
  yaw.Reset();
  const float nan_bias[3] = {NAN, 0.0f, 0.0f};
  yaw.SetBias(nan_bias);

  yaw.Update(LevelRaw(-10.0f), 0);
  yaw.Update(LevelRaw(-10.0f), 1000);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 350.0f, yaw.yaw_deg());

  RawImu nan_sample = LevelRaw(10.0f);
  nan_sample.gyro[2] = NAN;
  yaw.Update(nan_sample, 2000);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 350.0f, yaw.yaw_deg());
}

void test_nullptr_bias_and_overflow_inputs_remain_finite(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.SetBias(nullptr);
  yaw.BiasSample(nullptr);
  yaw.FinishBias();

  yaw.Update(LevelRaw(10.0f), 0);
  yaw.Update(LevelRaw(10.0f), 1000);
  const float baseline = yaw.yaw_deg();
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 10.0f, baseline);

  // Extreme finite gyro/accel values must not poison yaw_deg_ to NaN via float overflow.
  RawImu extreme = LevelRaw(3.4e38f);
  extreme.accel[1] = 1.0e25f;
  extreme.accel[2] = 1.0e25f;
  yaw.Update(extreme, 2000);
  TEST_ASSERT_TRUE(std::isfinite(yaw.yaw_deg()));
  TEST_ASSERT_TRUE(std::isfinite(yaw.yaw_rate_deg()));
  TEST_ASSERT_TRUE(yaw.yaw_deg() >= 0.0f && yaw.yaw_deg() < 360.0f);
}

void test_micros_rollover_integrates_cleanly(void) {
  YawTracker yaw;
  yaw.Reset();
  RawImu a = LevelRaw(90.0f);
  a.timestamp_us = 0xFFFF0000u;
  yaw.Update(a);

  RawImu b = LevelRaw(90.0f);
  // 1,000,000 us across 32-bit wraparound
  b.timestamp_us = a.timestamp_us + 1000000u;
  yaw.Update(b);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 90.0f, yaw.yaw_deg());
}

void test_nan_sample_does_not_corrupt_subsequent_dt(void) {
  YawTracker yaw;
  yaw.Reset();
  yaw.Update(LevelRaw(20.0f), 1000);

  RawImu bad = LevelRaw(20.0f);
  bad.accel[0] = NAN;
  yaw.Update(bad, 1500);

  // Next valid sample at 2000 ms integrates the full 1 s since 1000 ms cleanly.
  yaw.Update(LevelRaw(20.0f), 2000);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 20.0f, yaw.yaw_deg());
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_integrates_constant_yaw_rate);
  RUN_TEST(test_wraps_at_360_degrees);
  RUN_TEST(test_subtracts_gyro_bias);
  RUN_TEST(test_calibrates_bias_from_samples);
  RUN_TEST(test_tilt_compensates_yaw_rate);
  RUN_TEST(test_ignores_stale_samples);
  RUN_TEST(test_clamps_large_time_gap);
  RUN_TEST(test_stationary_does_not_accumulate_yaw);
  RUN_TEST(test_zupt_works_with_large_gyro_bias);
  RUN_TEST(test_trapezoidal_integration_is_accurate_on_ramp);
  RUN_TEST(test_stationary_initializes_and_tracks_tilt);
  RUN_TEST(test_backwards_timestamp_does_not_integrate);
  RUN_TEST(test_negative_yaw_wraps_and_rejects_non_finite_bias);
  RUN_TEST(test_nullptr_bias_and_overflow_inputs_remain_finite);
  RUN_TEST(test_micros_rollover_integrates_cleanly);
  RUN_TEST(test_nan_sample_does_not_corrupt_subsequent_dt);
  return UNITY_END();
}
