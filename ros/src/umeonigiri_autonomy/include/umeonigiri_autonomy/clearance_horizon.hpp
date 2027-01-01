// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>

namespace umeonigiri_autonomy {

/// Keep a terminal reverse clearance check within the configured prediction horizon.
inline double ReverseClearanceHorizon(double configured_horizon_s, double vx) {
  return std::min(configured_horizon_s, 0.20 / std::max(std::abs(vx), 0.05));
}

}  // namespace umeonigiri_autonomy
