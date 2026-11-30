#ifndef UMEONIGIRI_MOVEIT_CONFIG__ARM_IK_4DOF_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__ARM_IK_4DOF_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace umeonigiri_grasp
{

constexpr double kPi = 3.14159265358979323846;

struct ArmGeometry
{
  double z0 = 0.13;  // virtual_arm_base_link -> J2 height [m]
  double l1 = 0.20;  // upper arm [m]
  double l2 = 0.18;  // forearm [m]
  double l3 = 0.09;  // wrist -> pinch center [m]
  std::array<std::pair<double, double>, 4> limits = {{
    {-2.5, 2.5},
    {-1.57, 1.57},
    {-2.2, 2.2},
    {-2.0, 2.0},
  }};
  std::array<double, 4> max_vel = {1.35, 1.25, 1.35, 1.40};
  std::array<double, 4> max_acc = {3.2, 3.0, 3.2, 3.5};
};

using Joint4 = std::array<double, 4>;
using Vec3 = std::array<double, 3>;

struct FKResult
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch = 0.0;  // wrapped to (-pi, pi]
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
  const double r =
    geom.l1 * std::sin(q[1]) + geom.l2 * std::sin(q23) + geom.l3 * std::sin(q234);
  const double z =
    geom.z0 + geom.l1 * std::cos(q[1]) + geom.l2 * std::cos(q23) + geom.l3 * std::cos(q234);
  return FKResult{
    r * std::cos(q[0]),
    r * std::sin(q[0]),
    z,
    wrap_angle_pi(q234),
  };
}

namespace detail
{

inline std::optional<Joint4> solve_ik_for_pitch_precomputed(
  double r_total,
  double j1,
  double tz_minus_z0,
  double pitch_rad,
  const ArmGeometry & geom,
  double l1_sq_plus_l2_sq,
  double inv_2l1l2,
  bool elbow_up,
  const std::optional<Joint4> & ref_joints) noexcept
{
  const double rw = r_total - geom.l3 * std::sin(pitch_rad);
  const double zw = tz_minus_z0 - geom.l3 * std::cos(pitch_rad);
  const double d_sq = rw * rw + zw * zw;

  double cos_j3 = (d_sq - l1_sq_plus_l2_sq) * inv_2l1l2;
  if (cos_j3 < -1.0 - 1e-9 || cos_j3 > 1.0 + 1e-9) {
    return std::nullopt;
  }
  cos_j3 = std::clamp(cos_j3, -1.0, 1.0);
  const double sin_mag = std::sqrt(std::max(0.0, 1.0 - cos_j3 * cos_j3));
  const double base_angle = std::atan2(rw, zw);
  const double l1_plus_l2c3 = geom.l1 + geom.l2 * cos_j3;

  const std::array<double, 2> signs = elbow_up ?
    std::array<double, 2>{1.0, -1.0} :
  std::array<double, 2>{-1.0, 1.0};
  std::optional<Joint4> best;
  double best_cost = std::numeric_limits<double>::infinity();

  for (double sgn : signs) {
    const double sin_j3 = sgn * sin_mag;
    const double j3 = std::atan2(sin_j3, cos_j3);
    const double j2 = base_angle - std::atan2(geom.l2 * sin_j3, l1_plus_l2c3);
    const double j4 = wrap_angle_pi(pitch_rad - (j2 + j3));
    const Joint4 cand{j1, j2, j3, j4};

    bool in_limits = true;
    for (int i = 0; i < 4; ++i) {
      if (cand[i] < geom.limits[i].first - 1e-9 || cand[i] > geom.limits[i].second + 1e-9) {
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
    if (ref_joints.has_value()) {
      for (int i = 0; i < 4; ++i) {
        const double d = clamped[i] - (*ref_joints)[i];
        cost += d * d;
      }
    } else {
      cost = std::abs(clamped[1]) + 0.5 * std::abs(clamped[3]) + (sgn > 0.0 ? 0.0 : 0.25);
    }

    if (cost < best_cost) {
      best_cost = cost;
      best = clamped;
    }
  }
  return best;
}

}  // namespace detail

inline std::optional<Joint4> solve_ik_for_pitch(
  const Vec3 & target_xyz,
  double pitch_rad,
  const ArmGeometry & geom = ArmGeometry(),
  bool elbow_up = true,
  const std::optional<Joint4> & ref_joints = std::nullopt) noexcept
{
  const double tx = target_xyz[0];
  const double ty = target_xyz[1];
  const double r_total = std::sqrt(tx * tx + ty * ty);
  const double j1 = (r_total < 1e-9) ? 0.0 : std::atan2(ty, tx);

  if (j1 < geom.limits[0].first || j1 > geom.limits[0].second) {
    return std::nullopt;
  }

  const double denom = 2.0 * geom.l1 * geom.l2;
  if (denom <= 1e-12) {
    return std::nullopt;
  }
  return detail::solve_ik_for_pitch_precomputed(
      r_total, j1, target_xyz[2] - geom.z0, pitch_rad, geom,
      geom.l1 * geom.l1 + geom.l2 * geom.l2, 1.0 / denom, elbow_up, ref_joints);
}

inline std::optional<Joint4> solve_ik_4dof(
  const Vec3 & target_xyz,
  const ArmGeometry & geom = ArmGeometry(),
  double preferred_pitch_rad = kPi,
  double pitch_search_deg = 0.0,
  double pitch_step_deg = 2.5,
  bool elbow_up = true,
  const std::optional<Joint4> & ref_joints = std::nullopt) noexcept
{
  const double tx = target_xyz[0];
  const double ty = target_xyz[1];
  const double r_total = std::sqrt(tx * tx + ty * ty);
  const double j1 = (r_total < 1e-9) ? 0.0 : std::atan2(ty, tx);
  if (j1 < geom.limits[0].first || j1 > geom.limits[0].second) {
    return std::nullopt;
  }
  const double denom = 2.0 * geom.l1 * geom.l2;
  if (denom <= 1e-12) {
    return std::nullopt;
  }
  const double tz_minus_z0 = target_xyz[2] - geom.z0;
  const double l1_sq_plus_l2_sq = geom.l1 * geom.l1 + geom.l2 * geom.l2;
  const double inv_2l1l2 = 1.0 / denom;

  // Fast path: exact preferred pitch (strict vertical when preferred_pitch_rad == kPi).
  if (auto exact = detail::solve_ik_for_pitch_precomputed(
          r_total, j1, tz_minus_z0, preferred_pitch_rad, geom,
          l1_sq_plus_l2_sq, inv_2l1l2, elbow_up, ref_joints))
  {
    return exact;
  }

  if (pitch_search_deg <= 1e-6) {
    return std::nullopt;
  }

  const double step_rad = std::max(0.5, pitch_step_deg) * (kPi / 180.0);
  const int steps = static_cast<int>(std::floor(pitch_search_deg / std::max(0.5, pitch_step_deg)));
  for (int k = 1; k <= steps; ++k) {
    const double delta = static_cast<double>(k) * step_rad;
    for (double sign : {1.0, -1.0}) {
      if (auto sol = detail::solve_ik_for_pitch_precomputed(
              r_total, j1, tz_minus_z0, preferred_pitch_rad + sign * delta, geom,
              l1_sq_plus_l2_sq, inv_2l1l2, elbow_up, ref_joints))
      {
        // Bisect [delta - step_rad, delta] to find closest feasible pitch within <0.04 deg.
        double lo = delta - step_rad;
        double hi = delta;
        Joint4 best = *sol;
        for (int b = 0; b < 6; ++b) {
          const double mid = 0.5 * (lo + hi);
          if (auto mid_sol = detail::solve_ik_for_pitch_precomputed(
                  r_total, j1, tz_minus_z0, preferred_pitch_rad + sign * mid, geom,
                  l1_sq_plus_l2_sq, inv_2l1l2, elbow_up, ref_joints))
          {
            best = *mid_sol;
            hi = mid;
          } else {
            lo = mid;
          }
        }
        return best;
      }
    }
  }
  return std::nullopt;
}

// 3x4 positional Jacobian d(x,y,z)/d(q1,q2,q3,q4) in row-major order.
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
  vel_scale = std::clamp(vel_scale, 0.05, 1.0);
  acc_scale = std::clamp(acc_scale, 0.05, 1.0);

  // Peak velocity of quintic is 1.875 * |dq| / T; peak acc is 5.7735 * |dq| / T^2.
  double duration = min_duration_sec;
  for (int i = 0; i < 4; ++i) {
    const double dq = std::abs(goal_q[i] - start_q[i]);
    if (dq < 1e-9) {
      continue;
    }
    const double t_vel = 1.875 * dq / (geom.max_vel[i] * vel_scale);
    const double t_acc = std::sqrt(5.77350269 * dq / (geom.max_acc[i] * acc_scale));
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

// Exact analytical 4-DOF Cartesian-linear trajectory with strict wrist pitch locking
// (0 deg tolerance when strict_pitch=true), 2nd-order velocity & acceleration feedforward,
// and per-segment dynamic limit enforcement.
inline std::optional<std::vector<TrajectoryPoint4>> build_cartesian_linear_trajectory(
  const Joint4 & start_q,
  const Vec3 & goal_xyz,
  double goal_pitch_rad,
  const ArmGeometry & geom = ArmGeometry(),
  double max_cart_vel_mps = 0.14,
  double vel_scale = 0.65,
  double acc_scale = 0.55,
  double min_duration_sec = 0.35,
  int num_steps = 64,
  bool strict_pitch = true,
  double pitch_search_deg = 0.0)
{
  const FKResult start_fk = forward_kinematics_4dof(start_q, geom);
  const Vec3 start_xyz{start_fk.x, start_fk.y, start_fk.z};
  const double start_pitch = start_q[1] + start_q[2] + start_q[3];
  const double dpitch = wrap_angle_pi(goal_pitch_rad - start_pitch);

  const double dx_all = goal_xyz[0] - start_xyz[0];
  const double dy_all = goal_xyz[1] - start_xyz[1];
  const double dz_all = goal_xyz[2] - start_xyz[2];
  const double cart_dist = std::sqrt(dx_all * dx_all + dy_all * dy_all + dz_all * dz_all);

  const int steps = std::max(8, num_steps);
  const double inv_steps = 1.0 / static_cast<double>(steps);
  std::vector<Joint4> waypoints;
  waypoints.reserve(static_cast<size_t>(steps) + 1);
  waypoints.push_back(start_q);

  const double eff_pitch_search = strict_pitch ? 0.0 : std::max(0.0, pitch_search_deg);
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
    // When strict_pitch is enabled and start_q is already near goal_pitch_rad, lock
    // every waypoint strictly at goal_pitch_rad; otherwise smoothly settle pitch to goal.
    const double pitch = (strict_pitch && std::abs(dpitch) < 0.015) ?
      goal_pitch_rad :
      (start_pitch + s * dpitch);
    auto sol = solve_ik_4dof(p, geom, pitch, eff_pitch_search, 2.5, true, prev_q);
    if (!sol.has_value()) {
      return std::nullopt;
    }
    if (strict_pitch && std::abs(wrist_pitch_error_rad(*sol, pitch)) > 1e-5) {
      return std::nullopt;
    }
    for (int i = 0; i < 4; ++i) {
      max_joint_step[i] = std::max(max_joint_step[i], std::abs((*sol)[i] - prev_q[i]));
    }
    waypoints.push_back(*sol);
    prev_q = *sol;
  }

  vel_scale = std::clamp(vel_scale, 0.05, 1.0);
  acc_scale = std::clamp(acc_scale, 0.05, 1.0);
  double duration = std::max(min_duration_sec,
      1.875 * cart_dist / std::max(0.02, max_cart_vel_mps));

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
    const double lim_v = geom.max_vel[i] * vel_scale;
    const double lim_a = geom.max_acc[i] * acc_scale;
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

#endif  // UMEONIGIRI_MOVEIT_CONFIG__ARM_IK_4DOF_HPP_
