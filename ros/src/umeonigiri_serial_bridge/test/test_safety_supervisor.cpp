#include <gtest/gtest.h>

#include "umeonigiri_serial_bridge/safety_supervisor.hpp"

namespace msb = umeonigiri_serial_bridge;

TEST(SafetySupervisor, RequiresLinksBeforeDisarmedAndClearBeforeArm) {
  msb::SafetySupervisor s;
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kInit);
  s.armIfReady(true, true);
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kInit);
  s.updateLinks(true);
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kDisarmed);
  s.armIfReady(false, true);
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kDisarmed);
  s.armIfReady(true, false);
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kDisarmed);
  s.armIfReady(true, true);
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kArmed);
}

TEST(SafetySupervisor, TriggerLatchesUntilExplicitClear) {
  msb::SafetySupervisor s;
  s.updateLinks(true);
  s.armIfReady(true, true);
  s.triggerEstop(msb::kSourceFoc, 3);
  auto snap = s.snapshot();
  EXPECT_EQ(snap.state, msb::SafetyState::kEstopLatched);
  EXPECT_TRUE(snap.active);
  EXPECT_EQ(snap.source, msb::kSourceFoc);
  EXPECT_EQ(snap.reason, 3);
  EXPECT_TRUE(snap.can_clear);

  EXPECT_FALSE(s.tryClear(false));
  EXPECT_TRUE(s.snapshot().active);
  EXPECT_TRUE(s.tryClear(true));
  snap = s.snapshot();
  EXPECT_FALSE(snap.active);
  EXPECT_EQ(snap.state, msb::SafetyState::kDisarmed);
}

TEST(SafetySupervisor, ClearFailureRollsBackToLatched) {
  msb::SafetySupervisor s;
  s.updateLinks(true);
  s.triggerEstop(msb::kSourceMainBoard, 7);
  s.notifyClearFailed();
  EXPECT_EQ(s.snapshot().state, msb::SafetyState::kEstopLatched);
  EXPECT_TRUE(s.snapshot().active);
}
