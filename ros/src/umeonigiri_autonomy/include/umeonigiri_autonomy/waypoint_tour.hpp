// SPDX-License-Identifier: MIT
#pragma once

#include <vector>

namespace umeonigiri_autonomy {

struct TourWaypoint {
  double x;
  double y;
  double yaw;
  const char* label;
};

const std::vector<TourWaypoint>& TourWaypoints();

enum class TourAction {
  kNext,
  kStop,
  kSkip,
};

/// Takes raw action_msgs/msg/GoalStatus code (SUCCEEDED=4, CANCELED=5, ABORTED=6) to stay ROS-header-free.
TourAction ActionForResult(int result_code);

}  // namespace umeonigiri_autonomy
