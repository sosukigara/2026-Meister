// SPDX-License-Identifier: MIT
// Fixed-wrist position IK helpers shared by the manual arm controller and tests.
#ifndef UMEONIGIRI_WEBNAV_ARM_MANUAL_HPP_
#define UMEONIGIRI_WEBNAV_ARM_MANUAL_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

#include "umeonigiri_arm_kinematics/arm_ik_4dof.hpp"

namespace umeonigiri_webnav {
namespace arm_manual {

using umeonigiri_grasp::ArmGeometry;
using umeonigiri_grasp::Joint4;
using umeonigiri_grasp::kPi;
using umeonigiri_grasp::Vec3;

inline constexpr double kGripperMinM = 0.0;
inline constexpr double kGripperMaxM = 0.04;
inline constexpr double kPositionToleranceM = 2e-4;

struct WorkspaceBounds {
  double min_x;
  double max_x;
  double min_y;
  double max_y;
  double min_z;
  double max_z;
  double max_reach;
};

inline double clamp_gripper(double opening_m) noexcept {
  if (!std::isfinite(opening_m)) return kGripperMinM;
  return std::clamp(opening_m, kGripperMinM, kGripperMaxM);
}

inline WorkspaceBounds workspace_bounds(const ArmGeometry& geom) noexcept {
  const double reach = geom.l1 + geom.l2 + geom.l3;
  return WorkspaceBounds{-reach, reach, -reach, reach, geom.z0 - reach, geom.z0 + reach, reach};
}

// Reachable region is a sphere around the shoulder joint (J2) intersected with the joint limits.
inline bool inside_workspace(const Vec3& target, const ArmGeometry& geom) noexcept {
  if (!std::isfinite(target[0]) || !std::isfinite(target[1]) || !std::isfinite(target[2])) {
    return false;
  }
  const double dx = target[0];
  const double dy = target[1];
  const double dz = target[2] - geom.z0;
  const double max_reach = geom.l1 + geom.l2 + geom.l3;
  const double min_reach = std::max(0.0, geom.l1 - geom.l2 - geom.l3);
  const double radius_sq = dx * dx + dy * dy + dz * dz;
  return radius_sq <= max_reach * max_reach + 1e-9 &&
         radius_sq >= min_reach * min_reach - 1e-9;
}

inline void clamp_to_workspace(Vec3* target, const ArmGeometry& geom) noexcept {
  const WorkspaceBounds box = workspace_bounds(geom);
  (*target)[0] = std::clamp((*target)[0], box.min_x, box.max_x);
  (*target)[1] = std::clamp((*target)[1], box.min_y, box.max_y);
  (*target)[2] = std::clamp((*target)[2], box.min_z, box.max_z);
  const double dx = (*target)[0];
  const double dy = (*target)[1];
  const double dz = (*target)[2] - geom.z0;
  const double radius = std::sqrt(dx * dx + dy * dy + dz * dz);
  const double max_reach = geom.l1 + geom.l2 + geom.l3;
  const double min_reach = std::max(0.0, geom.l1 - geom.l2 - geom.l3);
  if (radius > max_reach && radius > 1e-9) {
    const double scale = max_reach / radius;
    (*target)[0] *= scale;
    (*target)[1] *= scale;
    (*target)[2] = geom.z0 + dz * scale;
  } else if (radius < min_reach && radius > 1e-9) {
    const double scale = min_reach / radius;
    (*target)[0] *= scale;
    (*target)[1] *= scale;
    (*target)[2] = geom.z0 + dz * scale;
  }
}

// Position-only IK with J4 held fixed. Solves the scalar wrist equation analytically:
// |p - l3 u(theta + q4)| = l1 where theta = q2 + q3, then checks both yaw directions.
inline std::optional<Joint4> solve_position_ik_fixed_j4(
    const Vec3& target, double q4, const Joint4& reference,
    const ArmGeometry& geom) noexcept {
  const double tx = target[0];
  const double ty = target[1];
  const double tz = target[2];
  if (!std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(tz) || !std::isfinite(q4) ||
      !std::isfinite(geom.z0) || !std::isfinite(geom.l1) || !std::isfinite(geom.l2) ||
      !std::isfinite(geom.l3) || geom.l1 <= 0.0 || geom.l2 <= 0.0 || geom.l3 < 0.0) {
    return std::nullopt;
  }
  const double q4_lo = geom.limits[3].first;
  const double q4_hi = geom.limits[3].second;
  if (q4 < q4_lo - 1e-9 || q4 > q4_hi + 1e-9) {
    return std::nullopt;
  }
  const double j4 = std::clamp(q4, q4_lo, q4_hi);
  const double raw_r = std::sqrt(tx * tx + ty * ty);
  const bool ref_valid = std::all_of(reference.begin(), reference.end(),
                                     [](double v) { return std::isfinite(v); });
  const double base_yaw = raw_r < 1e-9
      ? (ref_valid ? reference[0] : 0.0)
      : std::atan2(ty, tx);

  struct YawCandidate {
    double j1;
    double r;
  };
  const std::array<YawCandidate, 2> yaw_candidates = {{
      {base_yaw, raw_r},
      {umeonigiri_grasp::wrap_angle_pi(base_yaw + kPi), -raw_r},
  }};

  const double dz = tz - geom.z0;
  const double A = geom.l2 + geom.l3 * std::cos(j4);
  const double B = geom.l3 * std::sin(j4);
  const double R_sq = A * A + B * B;

  const double j1_lo = geom.limits[0].first;
  const double j1_hi = geom.limits[0].second;
  const double j2_lo = geom.limits[1].first;
  const double j2_hi = geom.limits[1].second;
  const double j3_lo = geom.limits[2].first;
  const double j3_hi = geom.limits[2].second;

  std::optional<Joint4> best;
  double best_cost = std::numeric_limits<double>::infinity();

  for (const auto& yc : yaw_candidates) {
    if (yc.j1 < j1_lo - 1e-7 || yc.j1 > j1_hi + 1e-7) continue;
    const double ps = yc.r;
    const double pz = dz;
    const double P = ps * A - pz * B;
    const double Q = ps * B + pz * A;
    const double M = std::hypot(P, Q);
    if (M < 1e-9) continue;
    const double C = 0.5 * (ps * ps + pz * pz + R_sq - geom.l1 * geom.l1);
    const double ratio = C / M;
    if (!std::isfinite(ratio) || ratio < -1.0 - 1e-7 || ratio > 1.0 + 1e-7) continue;
    const double alpha = std::asin(std::clamp(ratio, -1.0, 1.0));
    const double phi = std::atan2(Q, P);
    const std::array<double, 2> base_thetas = {alpha - phi, kPi - alpha - phi};
    for (const double base_theta : base_thetas) {
      for (int k = -1; k <= 1; ++k) {
        const double theta = base_theta + 2.0 * kPi * static_cast<double>(k);
        const double Rs = A * std::sin(theta) + B * std::cos(theta);
        const double Rz = A * std::cos(theta) - B * std::sin(theta);
        const double vs = ps - Rs;
        const double vz = pz - Rz;
        const double q2 = std::atan2(vs, vz);
        const double q3 = theta - q2;
        if (q2 < j2_lo - 1e-7 || q2 > j2_hi + 1e-7) continue;
        if (q3 < j3_lo - 1e-7 || q3 > j3_hi + 1e-7) continue;
        Joint4 candidate{std::clamp(yc.j1, j1_lo, j1_hi),
                         std::clamp(q2, j2_lo, j2_hi),
                         std::clamp(q3, j3_lo, j3_hi), j4};
        const auto fk = umeonigiri_grasp::forward_kinematics_4dof(candidate, geom);
        const double ex = fk.x - tx;
        const double ey = fk.y - ty;
        const double ez = fk.z - tz;
        if (std::sqrt(ex * ex + ey * ey + ez * ez) > kPositionToleranceM) continue;
        double cost = 0.0;
        if (ref_valid) {
          for (size_t i = 0; i < 4; ++i) {
            const double d = candidate[i] - reference[i];
            cost += d * d;
          }
        } else {
          for (size_t i = 0; i < 4; ++i) cost += candidate[i] * candidate[i];
        }
        if (cost < best_cost) {
          best_cost = cost;
          best = candidate;
        }
      }
    }
  }
  return best;
}

}  // namespace arm_manual
}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ARM_MANUAL_HPP_
