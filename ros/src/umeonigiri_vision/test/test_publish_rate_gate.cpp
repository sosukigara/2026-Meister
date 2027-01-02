// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "umeonigiri_vision/publish_rate_gate.hpp"

namespace umeonigiri_vision {
namespace {

TEST(PublishRateGate, FirstCallAlwaysPasses) {
  PublishRateGate gate(30.0);
  EXPECT_TRUE(gate.Ready(10.0));
}

TEST(PublishRateGate, BlocksFasterThanConfigured) {
  PublishRateGate gate(30.0);
  ASSERT_TRUE(gate.Ready(0.0));
  EXPECT_FALSE(gate.Ready(0.02));
  EXPECT_FALSE(gate.Ready(1.0 / 30.0 - 0.0001));
  EXPECT_TRUE(gate.Ready(1.0 / 30.0));
}

TEST(PublishRateGate, ZeroHzMeansUnlimited) {
  PublishRateGate gate(0.0);
  EXPECT_TRUE(gate.Ready(0.0));
  EXPECT_TRUE(gate.Ready(0.0));
}

TEST(PublishRateGate, RecoversOnClockRollbackAndRejectsNaN) {
  PublishRateGate gate(10.0);
  ASSERT_TRUE(gate.Ready(100.0));
  EXPECT_FALSE(gate.Ready(100.05));
  // Clock jumped backwards (e.g. sim_time reset): must not lock up permanently.
  EXPECT_TRUE(gate.Ready(1.0));
  EXPECT_FALSE(gate.Ready(std::numeric_limits<double>::quiet_NaN()));
}

TEST(PhaseRatePacer, Holds15HzOn295FpsCamera) {
  PhaseRatePacer pacer(15.0);
  const double cam_dt = 1.0 / 29.514;
  std::vector<double> fired;
  for (int i = 0; i < 300; ++i) {
    const double t = i * cam_dt;
    if (pacer.Ready(t)) {
      fired.push_back(t);
    }
  }
  ASSERT_GT(fired.size(), 100u);
  const double avg_hz = static_cast<double>(fired.size() - 1) / (fired.back() - fired.front());
  EXPECT_NEAR(avg_hz, 15.0, 0.15);
  // Must not burst more than two consecutive camera frames.
  int consecutive_single_step = 0;
  for (size_t i = 1; i < fired.size(); ++i) {
    if (fired[i] - fired[i - 1] < cam_dt * 1.5) {
      ++consecutive_single_step;
      EXPECT_LE(consecutive_single_step, 1);
    } else {
      consecutive_single_step = 0;
    }
  }
}

TEST(PhaseRatePacer, ResyncsAfterPauseAndRollback) {
  PhaseRatePacer pacer(15.0);
  ASSERT_TRUE(pacer.Ready(0.0));
  // Long idle pause (5s) must not trigger a catch-up burst.
  ASSERT_TRUE(pacer.Ready(5.0));
  EXPECT_FALSE(pacer.Ready(5.033));
  EXPECT_TRUE(pacer.Ready(5.067));
  // Clock rollback & NaN handling.
  EXPECT_TRUE(pacer.Ready(1.0));
  EXPECT_FALSE(pacer.Ready(std::numeric_limits<double>::quiet_NaN()));
}

}  // namespace
}  // namespace umeonigiri_vision
