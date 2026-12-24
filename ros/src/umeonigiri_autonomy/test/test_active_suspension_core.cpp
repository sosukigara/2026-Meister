// SPDX-License-Identifier: MIT
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "umeonigiri_autonomy/active_suspension_core.hpp"

using umeonigiri_autonomy::ActiveSuspensionConfig;
using umeonigiri_autonomy::ActiveSuspensionCore;
using umeonigiri_autonomy::ActiveSuspensionInput;
using umeonigiri_autonomy::SuspensionPhase;

namespace {

ActiveSuspensionConfig EnabledConfig() {
  ActiveSuspensionConfig cfg;
  cfg.enabled = true;
  cfg.geometry_verified = true;
  return cfg;
}

}  // namespace

TEST(ActiveSuspensionCoreTest, StaysIdleOnNormalFlatDriving) {
  ActiveSuspensionCore core(EnabledConfig());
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
  ActiveSuspensionCore core(EnabledConfig());
  ActiveSuspensionInput in;
  in.dt_sec = 0.02;
  in.cmd_vx_mps = 0.25;
  in.meas_vx_mps = 0.0;
  in.has_odom = true;

  // Trigger stall after >= 0.85 s.
  bool saw_front = false, saw_mid = false, saw_rear = false, saw_settle = false;
  for (int i = 0; i < 240; ++i) {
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
  ActiveSuspensionCore core(EnabledConfig());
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
  ActiveSuspensionCore core(EnabledConfig());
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

  ActiveSuspensionConfig bad = EnabledConfig();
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
  for (int i = 0; i < 60; ++i) {
    const auto out = core.Step(stall_in);
    for (double rad : out.target_rad) {
      EXPECT_TRUE(std::isfinite(rad));
    }
  }
  EXPECT_EQ(core.climb_cycles(), 1);
}

TEST(ActiveSuspensionCoreTest, SuppressesFalseStallDuringPostTurnForkRealignment) {
  ActiveSuspensionCore core(EnabledConfig());
  ActiveSuspensionInput turn_in;
  turn_in.dt_sec = 0.02;
  turn_in.cmd_vx_mps = 0.0;
  turn_in.cmd_wz_rads = 1.2;
  turn_in.meas_vx_mps = 0.0;
  turn_in.has_odom = true;
  for (int i = 0; i < 25; ++i) {
    EXPECT_EQ(core.Step(turn_in).phase, SuspensionPhase::kIdle);
  }

  // Immediately after pivot turn, forward velocity is transiently attenuated while 4WS forks slew.
  ActiveSuspensionInput start_in;
  start_in.dt_sec = 0.02;
  start_in.cmd_vx_mps = 0.35;
  start_in.cmd_wz_rads = 0.0;
  start_in.meas_vx_mps = 0.0;
  start_in.has_odom = true;
  for (int i = 0; i < 50; ++i) {  // 1.0 s < post_turn_grace (0.80 s) + stall_trigger (0.85 s)
    const auto out = core.Step(start_in);
    EXPECT_EQ(out.phase, SuspensionPhase::kIdle);
    EXPECT_FALSE(out.should_publish);
  }
  EXPECT_EQ(core.climb_cycles(), 0);
}

TEST(ActiveSuspensionCoreTest, DefaultConfigFailsClosedWithoutGates) {
  ActiveSuspensionInput stall_in;
  stall_in.dt_sec = 0.02;
  stall_in.cmd_vx_mps = 0.25;
  stall_in.meas_vx_mps = 0.0;
  stall_in.has_odom = true;

  ActiveSuspensionCore disabled;
  for (int i = 0; i < 100; ++i) {
    const auto out = disabled.Step(stall_in);
    EXPECT_EQ(out.phase, SuspensionPhase::kIdle);
    EXPECT_FALSE(out.should_publish);
  }
  EXPECT_EQ(disabled.climb_cycles(), 0);

  ActiveSuspensionConfig enabled_only = EnabledConfig();
  enabled_only.geometry_verified = false;
  ActiveSuspensionCore unverified(enabled_only);
  for (int i = 0; i < 100; ++i) {
    const auto out = unverified.Step(stall_in);
    EXPECT_FALSE(out.should_publish);
  }
  EXPECT_EQ(unverified.climb_cycles(), 0);

  ActiveSuspensionConfig verified_only = EnabledConfig();
  verified_only.enabled = false;
  ActiveSuspensionCore gated(verified_only);
  for (int i = 0; i < 100; ++i) {
    const auto out = gated.Step(stall_in);
    EXPECT_FALSE(out.should_publish);
  }
  EXPECT_EQ(gated.climb_cycles(), 0);

  ActiveSuspensionCore active(EnabledConfig());
  bool published = false;
  for (int i = 0; i < 100; ++i) {
    const auto out = active.Step(stall_in);
    published = published || out.should_publish;
  }
  EXPECT_TRUE(published);
  EXPECT_EQ(active.climb_cycles(), 1);
}

TEST(ActiveSuspensionCoreTest, AppliesPerAxisPolaritySigns) {
  ActiveSuspensionConfig cfg = EnabledConfig();
  cfg.axis_sign = {1.0, -1.0, -1.0, 1.0};
  ActiveSuspensionCore core(cfg);
  ActiveSuspensionInput stall_in;
  stall_in.dt_sec = 0.02;
  stall_in.cmd_vx_mps = 0.25;
  stall_in.meas_vx_mps = 0.0;
  stall_in.has_odom = true;

  for (int i = 0; i < 60; ++i) {
    const auto out = core.Step(stall_in);
    if (out.phase == SuspensionPhase::kFrontLift && out.should_publish) {
      EXPECT_LT(out.target_rad[0], 0.0);
      EXPECT_GT(out.target_rad[1], 0.0);
      EXPECT_LT(out.target_rad[2], 0.0);
      EXPECT_GT(out.target_rad[3], 0.0);
      return;
    }
  }
  FAIL() << "front lift phase never published";
}
