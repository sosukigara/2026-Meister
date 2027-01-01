// SPDX-License-Identifier: MIT
#pragma once

namespace umeonigiri_autonomy {

/// Returns the four-wheel steering component used to distinguish counter-phase pivot steering.
inline double ComputeSteerRotationComponentRad(double fl, double fr, double rl, double rr) {
  return 0.25 * (-fl + fr + rl - rr);
}

inline bool IsSteerFeedbackFresh(double age_s) {
  return age_s >= 0.0 && age_s <= 0.25;
}

}  // namespace umeonigiri_autonomy
