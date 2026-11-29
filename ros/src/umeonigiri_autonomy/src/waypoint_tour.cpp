// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/waypoint_tour.hpp"

namespace umeonigiri_autonomy {
namespace {

constexpr int kStatusSucceeded = 4;
constexpr int kStatusCanceled = 5;

}  // namespace

const std::vector<TourWaypoint>& TourWaypoints() {
  static const std::vector<TourWaypoint> kWaypoints{
      {-3.0, -1.5, 0.0, "bottom-left area"},
      {-0.5, -0.5, 1.57, "center"},
      {-3.5, 3.5, 3.14, "top-left room"},
      {-0.5, 0.0, 0.0, "back to center"},
      {3.0, -0.5, 0.0, "right side gap"},
      {3.5, 1.0, 1.57, "right corridor"},
      {3.5, -3.5, -1.57, "bottom-right area"},
      {-0.5, -3.5, 3.14, "bottom corridor"},
      {-4.0, -4.0, 0.0, "start position"},
  };
  return kWaypoints;
}

TourAction ActionForResult(int result_code) {
  // action_msgs/msg/GoalStatus: UNKNOWN=0, ACCEPTED=1, EXECUTING=2, CANCELING=3, SUCCEEDED=4, CANCELED=5, ABORTED=6
  switch (result_code) {
    case kStatusSucceeded:
      return TourAction::kNext;
    case kStatusCanceled:
      return TourAction::kStop;
    default:
      return TourAction::kSkip;
  }
}

}  // namespace umeonigiri_autonomy
