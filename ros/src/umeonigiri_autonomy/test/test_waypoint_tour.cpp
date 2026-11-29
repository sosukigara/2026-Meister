// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include "umeonigiri_autonomy/waypoint_tour.hpp"

namespace umeonigiri_autonomy {
namespace {

TEST(WaypointTour, HasNineStopsStartingBottomLeftAndEndingAtStart) {
  const auto& waypoints = TourWaypoints();
  ASSERT_EQ(waypoints.size(), 9u);
  EXPECT_DOUBLE_EQ(waypoints.front().x, -3.0);
  EXPECT_DOUBLE_EQ(waypoints.front().y, -1.5);
  EXPECT_DOUBLE_EQ(waypoints.back().x, -4.0);
  EXPECT_DOUBLE_EQ(waypoints.back().y, -4.0);
}

TEST(WaypointTour, SucceededGoesToNextStop) {
  EXPECT_EQ(ActionForResult(4), TourAction::kNext);
}

TEST(WaypointTour, CanceledStopsTheWholeTour) {
  EXPECT_EQ(ActionForResult(5), TourAction::kStop);
}

TEST(WaypointTour, AbortedSkipsOnlyThatStop) {
  EXPECT_EQ(ActionForResult(6), TourAction::kSkip);
}

TEST(WaypointTour, UnknownSkipsOnlyThatStop) {
  EXPECT_EQ(ActionForResult(0), TourAction::kSkip);
}

TEST(WaypointTour, AcceptedIsNotTreatedAsSuccess) {
  EXPECT_NE(ActionForResult(1), TourAction::kNext);
}

}  // namespace
}  // namespace umeonigiri_autonomy
