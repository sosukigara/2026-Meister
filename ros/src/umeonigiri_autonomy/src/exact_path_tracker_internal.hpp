// SPDX-License-Identifier: MIT
#pragma once

#include <cmath>

#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"

namespace umeonigiri_autonomy {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

inline double WrapAngle(double a) {
  if (a > kPi) {
    a -= kTwoPi;
    if (a > kPi) a = std::remainder(a, kTwoPi);
  } else if (a < -kPi) {
    a += kTwoPi;
    if (a < -kPi) a = std::remainder(a, kTwoPi);
  }
  return a;
}

TrackerConfig SanitizeTrackerConfig(TrackerConfig cfg);

}  // namespace umeonigiri_autonomy
