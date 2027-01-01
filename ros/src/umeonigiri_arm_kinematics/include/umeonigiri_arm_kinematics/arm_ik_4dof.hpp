#ifndef UMEONIGIRI_ARM_KINEMATICS__ARM_IK_4DOF_HPP_
#define UMEONIGIRI_ARM_KINEMATICS__ARM_IK_4DOF_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace umeonigiri_grasp
{

constexpr double kPi = 3.14159265358979323846;

// 4-DOF arm geometry from CAD (A0000_2026マイスター_全体.STEP / A0001_2026マイスター_アーム.STEP):
//   J1 = base yaw (Z)
//   J2 = shoulder pitch (Y), link l1 = 0.2860 m (P1001 upper boom)
//   J3 = elbow pitch (Y),    link l2 = 0.2805 m (P1010 forearm boom)
//   J4 = wrist pitch (Y),    link l3 = 0.1172 m (wrist -> P1029 finger pinch center)
struct ArmGeometry
{
  double z0 = 0.1310;  // virtual_arm_base_link -> J2 height [m] (CAD)
  double l1 = 0.2860;  // J2 shoulder -> J3 elbow [m] (CAD)
  double l2 = 0.2805;  // J3 elbow -> J4 wrist [m] (CAD)
  double l3 = 0.1172;  // J4 wrist -> pinch center [m] (CAD)
  std::array<std::pair<double, double>, 4> limits = {{
    {-2.5, 2.5},
    {-1.57, 1.5707963267948966},
    {-2.60, 2.60},
    {-2.60, 2.60},
  }};
  std::array<double, 4> max_vel = {2.4, 2.2, 2.4, 2.6};
  std::array<double, 4> max_acc = {6.5, 6.0, 6.5, 7.5};
};

using Joint4 = std::array<double, 4>;
using Vec3 = std::array<double, 3>;

struct FKResult
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch = 0.0;  // wrist pitch q2 + q3 + q4 wrapped to (-pi, pi]
};

struct TrajectoryPoint4
{
  double time_sec = 0.0;
  Joint4 positions{};
  Joint4 velocities{};
  Joint4 accelerations{};
};

inline double wrap_angle_pi(double angle) noexcept
{
  return std::remainder(angle, 2.0 * kPi);
}

inline double wrist_pitch_rad(const Joint4 & q) noexcept
{
  return wrap_angle_pi(q[1] + q[2] + q[3]);
}

inline double wrist_pitch_error_rad(const Joint4 & q, double target_pitch_rad = kPi) noexcept
{
  return wrap_angle_pi((q[1] + q[2] + q[3]) - target_pitch_rad);
}

inline FKResult forward_kinematics_4dof(
  const Joint4 & q, const ArmGeometry & geom = ArmGeometry()) noexcept
{
  const double q23 = q[1] + q[2];
  const double q234 = q23 + q[3];
  const double r = geom.l1 * std::sin(q[1]) + geom.l2 * std::sin(q23) + geom.l3 * std::sin(q234);
  const double z = geom.z0 + geom.l1 * std::cos(q[1]) + geom.l2 * std::cos(q23) +
    geom.l3 * std::cos(q234);
  return FKResult{
    r * std::cos(q[0]),
    r * std::sin(q[0]),
    z,
    wrap_angle_pi(q234),
  };
}

/// Clamp a joint vector to the arm's mechanical limits (non-finite values become neutral 0).
inline Joint4 clamp_joint_limits(
  const Joint4 & q, const ArmGeometry & geom = ArmGeometry()) noexcept
{
  Joint4 out{};
  for (size_t i = 0; i < 4; ++i) {
    const double lo = std::min(geom.limits[i].first, geom.limits[i].second);
    const double hi = std::max(geom.limits[i].first, geom.limits[i].second);
    out[i] = std::isfinite(q[i]) ? std::clamp(q[i], lo, hi) : 0.0;
  }
  return out;
}

namespace detail
{

inline std::optional<Joint4> solve_ik_4dof_fixed_pitch(
  const Vec3 & target_xyz,
  double pitch_rad,
  const ArmGeometry & geom,
  bool elbow_up,
  const std::optional<Joint4> & ref_joints) noexcept
{
  const double tx = target_xyz[0];
  const double ty = target_xyz[1];
  if (!std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(target_xyz[2]) ||
    !std::isfinite(pitch_rad) || !std::isfinite(geom.z0) || !std::isfinite(geom.l1) ||
    !std::isfinite(geom.l2) || !std::isfinite(geom.l3) || geom.l1 <= 0.0 || geom.l2 <= 0.0 ||
    geom.l3 < 0.0)
  {
    return std::nullopt;
  }
  const double denom = 2.0 * geom.l1 * geom.l2;
  if (!std::isfinite(denom) || denom <= 1e-12) {
    return std::nullopt;
  }

  const bool has_valid_ref = ref_joints.has_value() &&
    std::isfinite((*ref_joints)[0]) && std::isfinite((*ref_joints)[1]) &&
    std::isfinite((*ref_joints)[2]) && std::isfinite((*ref_joints)[3]);

  const double r_raw = std::sqrt(tx * tx + ty * ty);
  const double j1_fwd = (r_raw < 1e-9) ? (has_valid_ref ? (*ref_joints)[0] : 0.0) :
    std::atan2(ty, tx);

  // Evaluate both forward yaw (j1, +r, +pitch) and rear-folded yaw (j1+pi, -r, -pitch)
  // so targets behind the base (e.g. onboard rear bin where |atan2(y,x)| > j1_max) are reachable.
  struct YawCandidate
  {
    double j1;
    double r;
    double pitch;
    bool flipped;
  };
  const std::array<YawCandidate, 2> yaw_cands = {{
    {j1_fwd, r_raw, pitch_rad, false},
    {wrap_angle_pi(j1_fwd + kPi), -r_raw, wrap_angle_pi(-pitch_rad), true},
  }};

  const std::array<double, 2> signs = elbow_up ?
    std::array<double, 2>{1.0, -1.0} :
  std::array<double, 2>{-1.0, 1.0};

  std::optional<Joint4> best;
  double best_cost = std::numeric_limits<double>::infinity();

  for (const auto & yc : yaw_cands) {
    if (yc.j1 < geom.limits[0].first - 1e-9 || yc.j1 > geom.limits[0].second + 1e-9) {
      continue;
    }

    // Wrist center in the vertical (r, dz) plane.
    const double rw = yc.r - geom.l3 * std::sin(yc.pitch);
    const double dzw = (target_xyz[2] - geom.z0) - geom.l3 * std::cos(yc.pitch);
    const double d_sq = rw * rw + dzw * dzw;

    // Guard against the l1 == l2 folded shoulder-wrist singularity (d -> 0).
    if (d_sq < 1e-8) {
      continue;
    }

    double cos_j3 = (d_sq - geom.l1 * geom.l1 - geom.l2 * geom.l2) / denom;
    if (cos_j3 < -1.0 - 1e-9 || cos_j3 > 1.0 + 1e-9) {
      continue;
    }
    cos_j3 = std::clamp(cos_j3, -1.0, 1.0);

    const double sin_mag = std::sqrt(std::max(0.0, (1.0 - cos_j3) * (1.0 + cos_j3)));
    const double base_angle = std::atan2(rw, dzw);
    const double l1_plus_l2c3 = geom.l1 + geom.l2 * cos_j3;

    for (double sgn : signs) {
      const double sin_j3 = sgn * sin_mag;
      const double j3 = std::atan2(sin_j3, cos_j3);
      const double j2 = wrap_angle_pi(
        base_angle - std::atan2(geom.l2 * sin_j3, l1_plus_l2c3));
      const double j4 = wrap_angle_pi(yc.pitch - j2 - j3);
      const Joint4 cand{yc.j1, j2, j3, j4};

      bool in_limits = true;
      for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(cand[i]) ||
          cand[i] < geom.limits[i].first - 1e-9 || cand[i] > geom.limits[i].second + 1e-9)
        {
          in_limits = false;
          break;
        }
      }
      if (!in_limits) {
        continue;
      }

      const Joint4 clamped{
        std::clamp(cand[0], geom.limits[0].first, geom.limits[0].second),
        std::clamp(cand[1], geom.limits[1].first, geom.limits[1].second),
        std::clamp(cand[2], geom.limits[2].first, geom.limits[2].second),
        std::clamp(cand[3], geom.limits[3].first, geom.limits[3].second),
      };

      double cost = 0.0;
      if (has_valid_ref) {
        for (int i = 0; i < 4; ++i) {
          const double d = clamped[i] - (*ref_joints)[i];
          cost += d * d;
        }
      } else {
        const double branch_pen = ((elbow_up && sgn > 0.0) || (!elbow_up && sgn < 0.0)) ? 0.0 : 1.0;
        const double flip_pen = yc.flipped ? 0.5 : 0.0;
        cost = branch_pen + flip_pen + 0.05 * (clamped[1] * clamped[1] + clamped[2] * clamped[2]);
      }

      if (cost < best_cost) {
        best_cost = cost;
        best = clamped;
      }
    }
  }
  return best;
}

}  // namespace detail

// Closed-form analytical 4-DOF IK for (yaw, shoulder pitch, elbow pitch, wrist pitch).
// Solves with exact target_pitch_rad (default: pi = straight down) first.
// When strict_vertical_pitch is false and the exact pitch is unreachable (e.g. far reach
// beyond l1 + l2 = 0.28 m), searches outward from target_pitch_rad for the closest
// reachable wrist pitch so workspace reach extends up to ~l1 + l2 + l3 = 0.40 m.
inline std::optional<Joint4> solve_ik_4dof(
  const Vec3 & target_xyz,
  const ArmGeometry & geom = ArmGeometry(),
  bool elbow_up = true,
  const std::optional<Joint4> & ref_joints = std::nullopt,
  double target_pitch_rad = kPi,
  bool strict_vertical_pitch = false,
  double pitch_search_deg = 85.0) noexcept
{
  if (auto exact = detail::solve_ik_4dof_fixed_pitch(
        target_xyz, target_pitch_rad, geom, elbow_up, ref_joints);
    exact.has_value())
  {
    return exact;
  }

  if (strict_vertical_pitch || !std::isfinite(pitch_search_deg) || pitch_search_deg <= 0.0) {
    return std::nullopt;
  }

  // Hybrid fallback: find the exact continuous minimum pitch deviation from target_pitch_rad
  // via coarse bracket search + 16-iteration bisection (precision < 3e-5 deg) so
  // Cartesian trajectories and Hermite interpolation remain C1-smooth across reach boundaries.
  const double max_rad = std::clamp(pitch_search_deg, 1e-3, 135.0) * (kPi / 180.0);
  constexpr double kCoarseStep = 2.0 * (kPi / 180.0);
  const double coarse_step = std::min(kCoarseStep, max_rad);

  std::optional<Joint4> best;
  double best_score = std::numeric_limits<double>::infinity();

  for (double sgn : {-1.0, 1.0}) {
    double lo = 0.0;
    double hi = -1.0;
    std::optional<Joint4> hi_sol;
    double d = 0.0;
    while (d < max_rad) {
      d = std::min(max_rad, d + coarse_step);
      const double phi = wrap_angle_pi(target_pitch_rad + sgn * d);
      auto sol = detail::solve_ik_4dof_fixed_pitch(target_xyz, phi, geom, elbow_up, ref_joints);
      if (sol.has_value()) {
        hi = d;
        hi_sol = sol;
        break;
      }
      lo = d;
    }
    if (!hi_sol.has_value()) {
      continue;
    }
    // Bisect [lo, hi] to locate the exact continuous reachability boundary.
    for (int iter = 0; iter < 16; ++iter) {
      const double mid = 0.5 * (lo + hi);
      const double phi = wrap_angle_pi(target_pitch_rad + sgn * mid);
      auto sol = detail::solve_ik_4dof_fixed_pitch(target_xyz, phi, geom, elbow_up, ref_joints);
      if (sol.has_value()) {
        hi = mid;
        hi_sol = sol;
      } else {
        lo = mid;
      }
    }
    double score = hi;
    if (ref_joints.has_value() &&
      std::isfinite((*ref_joints)[0]) && std::isfinite((*ref_joints)[1]) &&
      std::isfinite((*ref_joints)[2]) && std::isfinite((*ref_joints)[3]))
    {
      double dq_sq = 0.0;
      for (int i = 0; i < 4; ++i) {
        const double diff = (*hi_sol)[i] - (*ref_joints)[i];
        dq_sq += diff * diff;
      }
      score += 0.25 * dq_sq;
    }
    if (score < best_score) {
      best_score = score;
      best = *hi_sol;
    }
  }
  return best;
}

// Exact 3x4 positional Jacobian d(x,y,z)/d(q1,q2,q3,q4) in row-major order.
inline std::array<std::array<double, 4>, 3> compute_jacobian_4dof(
  const Joint4 & q, const ArmGeometry & geom = ArmGeometry()) noexcept
{
  const double c1 = std::cos(q[0]);
  const double s1 = std::sin(q[0]);
  const double q23 = q[1] + q[2];
  const double q234 = q23 + q[3];

  const double s2 = std::sin(q[1]), c2 = std::cos(q[1]);
  const double s23 = std::sin(q23), c23 = std::cos(q23);
  const double s234 = std::sin(q234), c234 = std::cos(q234);

  const double r = geom.l1 * s2 + geom.l2 * s23 + geom.l3 * s234;
  const double dr_dq4 = geom.l3 * c234;
  const double dr_dq3 = geom.l2 * c23 + dr_dq4;
  const double dr_dq2 = geom.l1 * c2 + dr_dq3;

  const double dz_dq4 = -geom.l3 * s234;
  const double dz_dq3 = -geom.l2 * s23 + dz_dq4;
  const double dz_dq2 = -geom.l1 * s2 + dz_dq3;

  return {{
    {-r * s1, dr_dq2 * c1, dr_dq3 * c1, dr_dq4 * c1},
    {r * c1, dr_dq2 * s1, dr_dq3 * s1, dr_dq4 * s1},
    {0.0, dz_dq2, dz_dq3, dz_dq4},
  }};
}

// Minimum-jerk quintic trajectory in joint space: s(u) = 10u^3 - 15u^4 + 6u^5.
// Guarantees v(0)=v(T)=0 and a(0)=a(T)=0 so Gazebo PIDs track with <1 mrad error.
inline std::vector<TrajectoryPoint4> build_quintic_joint_trajectory(
  const Joint4 & start_q,
  const Joint4 & goal_q,
  const ArmGeometry & geom = ArmGeometry(),
  double vel_scale = 0.80,
  double acc_scale = 0.75,
  double min_duration_sec = 0.28,
  int num_steps = 32)
{
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(start_q[i]) || !std::isfinite(goal_q[i])) {
      return {};
    }
  }
  vel_scale = std::isfinite(vel_scale) ? std::clamp(vel_scale, 0.05, 1.0) : 0.80;
  acc_scale = std::isfinite(acc_scale) ? std::clamp(acc_scale, 0.05, 1.0) : 0.75;
  const double safe_min_dur = std::isfinite(min_duration_sec) ? min_duration_sec : 0.28;

  // Peak velocity of quintic is 1.875 * |dq| / T; peak acc is 5.7735 * |dq| / T^2.
  double duration = std::max(1e-3, safe_min_dur);
  for (int i = 0; i < 4; ++i) {
    const double dq = std::abs(goal_q[i] - start_q[i]);
    if (dq < 1e-9) {
      continue;
    }
    const double raw_v = std::isfinite(geom.max_vel[i]) ? geom.max_vel[i] : 1.0;
    const double raw_a = std::isfinite(geom.max_acc[i]) ? geom.max_acc[i] : 2.0;
    const double lim_v = std::max(1e-3, raw_v * vel_scale);
    const double lim_a = std::max(1e-3, raw_a * acc_scale);
    const double t_vel = 1.875 * dq / lim_v;
    const double t_acc = std::sqrt(5.77350269 * dq / lim_a);
    duration = std::max({duration, t_vel, t_acc});
  }

  const int steps = std::max(2, num_steps);
  const double inv_steps = 1.0 / static_cast<double>(steps);
  const double inv_dur = 1.0 / duration;
  const double inv_dur_sq = inv_dur * inv_dur;

  std::vector<TrajectoryPoint4> pts;
  pts.reserve(static_cast<size_t>(steps) + 1);
  for (int k = 0; k <= steps; ++k) {
    const double u = static_cast<double>(k) * inv_steps;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u3 * u;
    const double u5 = u4 * u;

    const double s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    const double ds = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) * inv_dur;
    const double dds = (60.0 * u - 180.0 * u2 + 120.0 * u3) * inv_dur_sq;

    TrajectoryPoint4 pt;
    pt.time_sec = u * duration;
    for (int i = 0; i < 4; ++i) {
      const double dq = goal_q[i] - start_q[i];
      pt.positions[i] = start_q[i] + s * dq;
      pt.velocities[i] = ds * dq;
      pt.accelerations[i] = dds * dq;
    }
    pts.push_back(pt);
  }
  return pts;
}

// Exact analytical 4-DOF Cartesian-linear trajectory with 2nd-order velocity & acceleration
// feedforward and per-segment dynamic limit enforcement.
inline std::optional<std::vector<TrajectoryPoint4>> build_cartesian_linear_trajectory(
  const Joint4 & start_q,
  const Vec3 & goal_xyz,
  const ArmGeometry & geom = ArmGeometry(),
  double max_cart_vel_mps = 0.14,
  double vel_scale = 0.65,
  double acc_scale = 0.55,
  double min_duration_sec = 0.35,
  int num_steps = 64,
  bool elbow_up = true,
  double target_pitch_rad = kPi,
  bool strict_vertical_pitch = false,
  double pitch_search_deg = 85.0)
{
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(start_q[i])) {
      return std::nullopt;
    }
  }
  if (!std::isfinite(goal_xyz[0]) || !std::isfinite(goal_xyz[1]) || !std::isfinite(goal_xyz[2]) ||
    !std::isfinite(target_pitch_rad))
  {
    return std::nullopt;
  }
  const FKResult start_fk = forward_kinematics_4dof(start_q, geom);
  const Vec3 start_xyz{start_fk.x, start_fk.y, start_fk.z};

  const double dx_all = goal_xyz[0] - start_xyz[0];
  const double dy_all = goal_xyz[1] - start_xyz[1];
  const double dz_all = goal_xyz[2] - start_xyz[2];
  const double cart_dist = std::sqrt(dx_all * dx_all + dy_all * dy_all + dz_all * dz_all);

  // Determine end pitch so wrist pitch interpolates smoothly along the linear segment.
  auto goal_sol = solve_ik_4dof(
      goal_xyz, geom, elbow_up, start_q, target_pitch_rad, strict_vertical_pitch,
      pitch_search_deg);
  if (!goal_sol.has_value()) {
    return std::nullopt;
  }
  const double start_r = start_fk.x * std::cos(start_q[0]) + start_fk.y * std::sin(start_q[0]);
  const double goal_r = goal_xyz[0] * std::cos((*goal_sol)[0]) +
    goal_xyz[1] * std::sin((*goal_sol)[0]);
  const double start_pitch = (start_r < 0.0) ? -start_fk.pitch : start_fk.pitch;
  const double raw_goal_pitch = wrist_pitch_rad(*goal_sol);
  const double goal_pitch = (goal_r < 0.0) ? -raw_goal_pitch : raw_goal_pitch;
  const double d_pitch = wrap_angle_pi(goal_pitch - start_pitch);

  const int steps = std::max(8, num_steps);
  const double inv_steps = 1.0 / static_cast<double>(steps);
  std::vector<Joint4> waypoints;
  waypoints.reserve(static_cast<size_t>(steps) + 1);
  waypoints.push_back(start_q);

  Joint4 prev_q = start_q;
  double max_joint_step[4] = {0.0, 0.0, 0.0, 0.0};
  for (int k = 1; k <= steps; ++k) {
    const double u = static_cast<double>(k) * inv_steps;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double s = 10.0 * u3 - 15.0 * u3 * u + 6.0 * u3 * u2;

    const Vec3 p{
      start_xyz[0] + s * dx_all,
      start_xyz[1] + s * dy_all,
      start_xyz[2] + s * dz_all,
    };
    const double desired_pitch = wrap_angle_pi(start_pitch + s * d_pitch);
    auto sol = solve_ik_4dof(
        p, geom, elbow_up, prev_q, desired_pitch, strict_vertical_pitch, pitch_search_deg);
    if (!sol.has_value()) {
      return std::nullopt;
    }
    for (int i = 0; i < 4; ++i) {
      const double dq = std::abs((*sol)[i] - prev_q[i]);
      if (dq > 0.55) {
        return std::nullopt;
      }
      max_joint_step[i] = std::max(max_joint_step[i], dq);
    }
    waypoints.push_back(*sol);
    prev_q = *sol;
  }

  vel_scale = std::isfinite(vel_scale) ? std::clamp(vel_scale, 0.05, 1.0) : 0.65;
  acc_scale = std::isfinite(acc_scale) ? std::clamp(acc_scale, 0.05, 1.0) : 0.55;
  const double safe_min_dur = std::isfinite(min_duration_sec) ? min_duration_sec : 0.35;
  const double safe_cart_vel = std::isfinite(max_cart_vel_mps) ? max_cart_vel_mps : 0.14;
  double duration = std::max({1e-3, safe_min_dur,
        1.875 * cart_dist / std::max(0.02, safe_cart_vel)});

  // Enforce both per-segment velocity and 2nd-order acceleration limits across all joints.
  double max_d2q[4] = {0.0, 0.0, 0.0, 0.0};
  for (int k = 1; k < steps; ++k) {
    const auto & qm = waypoints[static_cast<size_t>(k - 1)];
    const auto & q0 = waypoints[static_cast<size_t>(k)];
    const auto & qp = waypoints[static_cast<size_t>(k + 1)];
    for (int i = 0; i < 4; ++i) {
      max_d2q[i] = std::max(max_d2q[i], std::abs(qp[i] - 2.0 * q0[i] + qm[i]));
    }
  }
  for (int i = 0; i < 4; ++i) {
    const double raw_v = std::isfinite(geom.max_vel[i]) ? geom.max_vel[i] : 1.0;
    const double raw_a = std::isfinite(geom.max_acc[i]) ? geom.max_acc[i] : 2.0;
    const double lim_v = std::max(1e-3, raw_v * vel_scale);
    const double lim_a = std::max(1e-3, raw_a * acc_scale);
    if (max_joint_step[i] > 1e-9) {
      duration = std::max(duration, max_joint_step[i] * static_cast<double>(steps) / lim_v);
    }
    if (max_d2q[i] > 1e-9) {
      duration = std::max(duration, static_cast<double>(steps) * std::sqrt(max_d2q[i] / lim_a));
    }
  }

  std::vector<TrajectoryPoint4> traj;
  traj.reserve(waypoints.size());
  const double dt = duration * inv_steps;
  const double inv_2dt = 0.5 / dt;
  const double inv_dt_sq = 1.0 / (dt * dt);
  for (int k = 0; k <= steps; ++k) {
    TrajectoryPoint4 pt;
    pt.time_sec = static_cast<double>(k) * dt;
    pt.positions = waypoints[static_cast<size_t>(k)];
    if (k > 0 && k < steps) {
      const auto & qm = waypoints[static_cast<size_t>(k - 1)];
      const auto & q0 = waypoints[static_cast<size_t>(k)];
      const auto & qp = waypoints[static_cast<size_t>(k + 1)];
      for (int i = 0; i < 4; ++i) {
        pt.velocities[i] = (qp[i] - qm[i]) * inv_2dt;
        pt.accelerations[i] = (qp[i] - 2.0 * q0[i] + qm[i]) * inv_dt_sq;
      }
    }
    traj.push_back(pt);
  }
  return traj;
}

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_ARM_KINEMATICS__ARM_IK_4DOF_HPP_
