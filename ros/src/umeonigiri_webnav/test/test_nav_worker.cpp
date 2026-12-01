// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <vector>

#include "umeonigiri_webnav/nav_worker.hpp"

namespace umeonigiri_webnav {
namespace {

TEST(PartitionTourLegs, EmptyTourProducesNoLegs) {
  EXPECT_TRUE(PartitionTourLegs({}).empty());
}

TEST(PartitionTourLegs, AllStopWaypointsBecomeSinglePointLegs) {
  const std::vector<Waypoint> wps = {
      {0.0, 0.0, 0.0, true},
      {1.0, 0.0, 0.0, true},
      {2.0, 0.0, 0.0, true},
  };
  const auto legs = PartitionTourLegs(wps);
  ASSERT_EQ(legs.size(), 3u);
  EXPECT_EQ(legs[0].start, 0u);
  EXPECT_EQ(legs[0].end, 0u);
  EXPECT_EQ(legs[1].start, 1u);
  EXPECT_EQ(legs[1].end, 1u);
  EXPECT_EQ(legs[2].start, 2u);
  EXPECT_EQ(legs[2].end, 2u);
}

TEST(PartitionTourLegs, AllPassThroughBecomesSingleMultiPoseLeg) {
  const std::vector<Waypoint> wps = {
      {0.0, 0.0, 0.0, false},
      {1.0, 0.0, 0.0, false},
      {2.0, 0.0, 0.0, false},
  };
  const auto legs = PartitionTourLegs(wps);
  ASSERT_EQ(legs.size(), 1u);
  EXPECT_EQ(legs[0].start, 0u);
  EXPECT_EQ(legs[0].end, 2u);
}

TEST(PartitionTourLegs, SplitsMixedPassAndStopWaypoints) {
  const std::vector<Waypoint> wps = {
      {0.0, 0.0, 0.0, true},   // leg 0: [0..0]
      {1.0, 0.0, 0.0, false},  // leg 1: [1..3]
      {2.0, 0.0, 0.0, false},
      {3.0, 0.0, 0.0, true},
      {4.0, 0.0, 0.0, false},  // leg 2: [4..5]
      {5.0, 0.0, 0.0, false},
  };
  const auto legs = PartitionTourLegs(wps);
  ASSERT_EQ(legs.size(), 3u);
  EXPECT_EQ(legs[0].start, 0u);
  EXPECT_EQ(legs[0].end, 0u);
  EXPECT_EQ(legs[1].start, 1u);
  EXPECT_EQ(legs[1].end, 3u);
  EXPECT_EQ(legs[2].start, 4u);
  EXPECT_EQ(legs[2].end, 5u);
}

}  // namespace
}  // namespace umeonigiri_webnav
