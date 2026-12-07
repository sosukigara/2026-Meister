// SPDX-License-Identifier: MIT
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

  // Trigger stall after >= 0.30 s.
  bool saw_front = false, saw_mid = false, saw_rear = false, saw_settle = false;
  for (int i = 0; i < 200; ++i) {
    const auto out = core.Step(in);
    if (out.phase == SuspensionPhase::kFrontLift) {
      saw_front = true;
      EXPECT_LT(out.target_rad[0], -0.30);
      EXPECT_GT(out.target_rad[2], 0.30);
      EXPECT_TRUE(out.should_publish);
    } else if (out.phase == SuspensionPhase::kMidLift) {
      saw_mid = true;
      EXPECT_GT(out.target_rad[0], 0.10);
      EXPECT_LT(out.target_rad[2], -0.30);
    } else if (out.phase == SuspensionPhase::kRearLift) {
      saw_rear = true;
      EXPECT_GT(out.target_rad[2], 0.30);
    } else if (out.phase == SuspensionPhase::kSettle) {
      saw_settle = true;
      EXPECT_DOUBLE_EQ(out.target_rad[0], 0.0);
      EXPECT_DOUBLE_EQ(out.target_rad[2], 0.0);
    }
    if (saw_settle && out.phase == SuspensionPhase::kIdle) break;
  }

  EXPECT_TRUE(saw_front);
  EXPECT_TRUE(saw_mid);
  EXPECT_TRUE(saw_rear);
  EXPECT_TRUE(saw_settle);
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
