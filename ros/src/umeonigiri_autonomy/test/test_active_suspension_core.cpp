// SPDX-License-Identifier: MIT
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "umeonigiri_autonomy/active_suspension_core.hpp"

using umeonigiri_autonomy::ActiveSuspensionConfig;
using umeonigiri_autonomy::ActiveSuspensionCore;
using umeonigiri_autonomy::ActiveSuspensionInput;
using umeonigiri_autonomy::SuspensionPhase;

TEST(ActiveSuspensionCoreTest, StaysIdleOnNormalFlatDriving) {
  ActiveSuspensionCore core;
  ActiveSuspensionInput in;
  in.dt_sec = 0.02;
  in.cmd_vx_mps = 0.25;
  in.meas_vx_mps = 0.24;
  in.has_odom = true;

  for (int i = 0; i < 100; ++i) {
    const auto out = core.Step(in);
    EXPECT_EQ(out.phase, SuspensionPhase::kIdle);
    EXPECT_FALSE(out.should_publish);
  }
  EXPECT_EQ(core.climb_cycles(), 0);
}

TEST(ActiveSuspensionCoreTest, RunsFullFourPhaseCycleOnForwardStall) {
  ActiveSuspensionCore core;
  ActiveSuspensionInput in;
  in.dt_sec = 0.02;
  in.cmd_vx_mps = 0.25;
  in.meas_vx_mps = 0.0;
  in.has_odom = true;

  // Trigger stall after >= 0.30 s; outputs ramp under slew-rate limit (1.5 rad/s).
  bool saw_front = false, saw_mid = false, saw_rear = false, saw_settle = false;
  double min_front_rocker = 0.0, max_front_bogie = 0.0;
  double max_mid_rocker = 0.0, min_mid_bogie = 0.0;
  double max_rear_bogie = 0.0;
  double settle_end_rocker = 1.0, settle_end_bogie = 1.0;
  std::array<double, 4> prev = {0.0, 0.0, 0.0, 0.0};
  for (int i = 0; i < 200; ++i) {
    const auto out = core.Step(in);
    for (std::size_t j = 0; j < 4; ++j) {
      EXPECT_LE(std::abs(out.target_rad[j] - prev[j]), 1.5 * in.dt_sec + 1e-9);
    }
    prev = out.target_rad;
    if (out.phase == SuspensionPhase::kFrontLift) {
      saw_front = true;
      min_front_rocker = std::min(min_front_rocker, out.target_rad[0]);
      max_front_bogie = std::max(max_front_bogie, out.target_rad[2]);
      EXPECT_TRUE(out.should_publish);
    } else if (out.phase == SuspensionPhase::kMidLift) {
      saw_mid = true;
      max_mid_rocker = std::max(max_mid_rocker, out.target_rad[0]);
      min_mid_bogie = std::min(min_mid_bogie, out.target_rad[2]);
    } else if (out.phase == SuspensionPhase::kRearLift) {
      saw_rear = true;
      max_rear_bogie = std::max(max_rear_bogie, out.target_rad[2]);
    } else if (out.phase == SuspensionPhase::kSettle) {
      saw_settle = true;
      settle_end_rocker = out.target_rad[0];
      settle_end_bogie = out.target_rad[2];
    }
    if (saw_settle && out.phase == SuspensionPhase::kIdle) break;
  }

  EXPECT_TRUE(saw_front);
  EXPECT_LT(min_front_rocker, -0.30);
  EXPECT_GT(max_front_bogie, 0.30);
  EXPECT_TRUE(saw_mid);
  EXPECT_GT(max_mid_rocker, 0.10);
  EXPECT_LT(min_mid_bogie, -0.30);
  EXPECT_TRUE(saw_rear);
  EXPECT_GT(max_rear_bogie, 0.30);
  EXPECT_TRUE(saw_settle);
  EXPECT_DOUBLE_EQ(settle_end_rocker, 0.0);
  EXPECT_DOUBLE_EQ(settle_end_bogie, 0.0);
  EXPECT_EQ(core.climb_cycles(), 1);
}

TEST(ActiveSuspensionCoreTest, IgnoresInPlaceRotation) {
  ActiveSuspensionCore core;
  ActiveSuspensionInput in;
  in.dt_sec = 0.02;
  in.cmd_vx_mps = 0.10;
  in.cmd_wz_rads = 0.60;
  in.meas_vx_mps = 0.0;
  in.has_odom = true;

  for (int i = 0; i < 60; ++i) {
    const auto out = core.Step(in);
    EXPECT_EQ(out.phase, SuspensionPhase::kIdle);
  }
}

TEST(ActiveSuspensionCoreTest, YieldsToManualAndResumesOnNeutralReset) {
  ActiveSuspensionCore core;
  core.NotifyManualOverride(false);

  ActiveSuspensionInput in;
  in.dt_sec = 0.02;
  in.cmd_vx_mps = 0.25;
  in.meas_vx_mps = 0.0;
  in.has_odom = true;

  for (int i = 0; i < 40; ++i) {
    const auto out = core.Step(in);
    EXPECT_EQ(out.phase, SuspensionPhase::kManualHold);
    EXPECT_FALSE(out.should_publish);
  }

  core.NotifyManualOverride(true);
  EXPECT_EQ(core.phase(), SuspensionPhase::kIdle);
}

TEST(ActiveSuspensionCoreTest, SanitizesInvalidConfigAndGuardsNonFiniteInputs) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  ActiveSuspensionConfig bad;
  bad.max_rocker_rad = -0.5;
  bad.max_bogie_rad = nan;
  bad.speed_filter_alpha = nan;
  bad.stall_trigger_sec = -1.0;
  bad.front_lift_sec = 0.0;
  bad.front_lift_rocker_rad = nan;

  ActiveSuspensionCore core(bad);

  // Non-finite dt or cmd must not trigger stall or emit NaN targets.
  ActiveSuspensionInput bad_in;
  bad_in.dt_sec = inf;
  bad_in.cmd_vx_mps = inf;
  bad_in.cmd_wz_rads = 0.0;
  bad_in.meas_vx_mps = 0.0;
  bad_in.has_odom = true;
  const auto out1 = core.Step(bad_in);
  EXPECT_EQ(out1.phase, SuspensionPhase::kIdle);
  for (double rad : out1.target_rad) {
    EXPECT_TRUE(std::isfinite(rad));
  }

  // After bad config is sanitized, finite forward stall still cycles cleanly with finite targets.
  ActiveSuspensionInput stall_in;
  stall_in.dt_sec = 0.02;
  stall_in.cmd_vx_mps = 0.25;
  stall_in.meas_vx_mps = 0.0;
  stall_in.has_odom = true;
  for (int i = 0; i < 30; ++i) {
    const auto out = core.Step(stall_in);
    for (double rad : out.target_rad) {
      EXPECT_TRUE(std::isfinite(rad));
    }
  }
  EXPECT_EQ(core.climb_cycles(), 1);
}
