#ifndef UMEONIGIRI_MOVEIT_CONFIG__EYE_IN_HAND_KINEMATICS_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__EYE_IN_HAND_KINEMATICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"

namespace umeonigiri_grasp
{

using Mat3 = std::array<std::array<double, 3>, 3>;

// Defaults match EMEET SmartCam C960 (1920x1080, 90 deg dFOV -> 82.15 deg / 1.4338 rad hFOV).
struct CameraIntrinsics
{
  int width = 1920;
  int height = 1080;
  double hfov_rad = 1.4338;

  double fx() const noexcept
  {
    const double safe_w = static_cast<double>(std::max(1, width));
    const double finite_fov = std::isfinite(hfov_rad) ? hfov_rad : 1.4338;
    const double safe_fov = std::clamp(finite_fov, 0.1, kPi - 0.1);
    return safe_w / (2.0 * std::tan(safe_fov * 0.5));
  }
  double fy() const noexcept {return fx();}
  // Matches pinhole optical center in both Gazebo OGRE2 and standard OpenCV calibration.
  double cx() const noexcept {return (static_cast<double>(std::max(1, width)) - 1.0) * 0.5;}
  double cy() const noexcept {return (static_cast<double>(std::max(1, height)) - 1.0) * 0.5;}
};

struct EyeInHandMount
{
  Vec3 xyz_wrist = {-0.062, 0.0, 0.030};
  Vec3 rpy_wrist = {0.0, -kPi * 0.5, 0.0};
};

inline Mat3 mat3_mul(const Mat3 & a, const Mat3 & b) noexcept
{
  Mat3 out{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
  return out;
}

inline Vec3 mat3_vec(const Mat3 & m, const Vec3 & v) noexcept
{
  return Vec3{
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  };
}

inline Mat3 rot_x(double a) noexcept
{
  const double c = std::cos(a), s = std::sin(a);
  return {{{1.0, 0.0, 0.0}, {0.0, c, -s}, {0.0, s, c}}};
}

inline Mat3 rot_y(double a) noexcept
{
  const double c = std::cos(a), s = std::sin(a);
  return {{{c, 0.0, s}, {0.0, 1.0, 0.0}, {-s, 0.0, c}}};
}

inline Mat3 rot_z(double a) noexcept
{
  const double c = std::cos(a), s = std::sin(a);
  return {{{c, -s, 0.0}, {s, c, 0.0}, {0.0, 0.0, 1.0}}};
}

inline Mat3 rpy_to_mat3(double roll, double pitch, double yaw) noexcept
{
  return mat3_mul(rot_z(yaw), mat3_mul(rot_y(pitch), rot_x(roll)));
}

inline std::pair<Vec3, Mat3> wrist_pose_in_base(
  const Joint4 & q, const ArmGeometry & geom = ArmGeometry()) noexcept
{
  const double q23 = q[1] + q[2];
  const double q234 = q23 + q[3];
  const double c1 = std::cos(q[0]), s1 = std::sin(q[0]);
  const double cp = std::cos(q234), sp = std::sin(q234);
  const double r_w = geom.l1 * std::sin(q[1]) + geom.l2 * std::sin(q23);
  const double z_w = geom.z0 + geom.l1 * std::cos(q[1]) + geom.l2 * std::cos(q23);
  const Vec3 pos{r_w * c1, r_w * s1, z_w};
  // Direct analytic R_z(q0) * R_y(q234) without temporary 3x3 matrix multiply.
  const Mat3 rot{{{c1 * cp, -s1, c1 * sp},
    {s1 * cp, c1, s1 * sp},
    {-sp, 0.0, cp}}};
  return {pos, rot};
}

// Returns (camera_pos_base, R_base_optical) matching ROS optical frame (+Z forward, +X right, +Y down).
inline std::pair<Vec3, Mat3> eye_in_hand_camera_pose(
  const Joint4 & q,
  const ArmGeometry & geom = ArmGeometry(),
  const EyeInHandMount & mount = EyeInHandMount()) noexcept
{
  const auto [w_pos, w_rot] = wrist_pose_in_base(q, geom);
  const Vec3 offset = mat3_vec(w_rot, mount.xyz_wrist);
  const Vec3 cam_pos{w_pos[0] + offset[0], w_pos[1] + offset[1], w_pos[2] + offset[2]};

  const Mat3 r_wrist_cam = rpy_to_mat3(mount.rpy_wrist[0], mount.rpy_wrist[1], mount.rpy_wrist[2]);
  const Mat3 r_base_cam = mat3_mul(w_rot, r_wrist_cam);

  // Optical frame relative to camera link (URDF rpy = -pi/2, 0, -pi/2):
  // optical X = -cam Y, optical Y = -cam Z, optical Z = +cam X.
  const Mat3 r_base_opt{{
    {-r_base_cam[0][1], -r_base_cam[0][2], r_base_cam[0][0]},
    {-r_base_cam[1][1], -r_base_cam[1][2], r_base_cam[1][0]},
    {-r_base_cam[2][1], -r_base_cam[2][2], r_base_cam[2][0]},
  }};
  return {cam_pos, r_base_opt};
}

inline std::optional<Vec3> pixel_to_base_3d(
  double u,
  double v,
  double plane_z,
  const Vec3 & cam_pos,
  const Mat3 & r_base_opt,
  const CameraIntrinsics & intr = CameraIntrinsics(),
  double min_r = 0.05,
  double max_r = 0.55) noexcept
{
  if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(plane_z) ||
    !std::isfinite(cam_pos[0]) || !std::isfinite(cam_pos[1]) || !std::isfinite(cam_pos[2]) ||
    !std::isfinite(min_r) || !std::isfinite(max_r) || min_r < 0.0 || max_r < min_r)
  {
    return std::nullopt;
  }
  const double inv_f = 1.0 / intr.fx();
  const Vec3 ray_opt{(u - intr.cx()) * inv_f, (v - intr.cy()) * inv_f, 1.0};
  const Vec3 ray_base = mat3_vec(r_base_opt, ray_opt);
  if (!std::isfinite(ray_base[0]) || !std::isfinite(ray_base[1]) || !std::isfinite(ray_base[2]) ||
    ray_base[2] >= -1e-4)
  {
    return std::nullopt;
  }
  const double t = (plane_z - cam_pos[2]) / ray_base[2];
  if (!std::isfinite(t) || t <= 0.02 || t > 3.0) {
    return std::nullopt;
  }
  const double x = cam_pos[0] + t * ray_base[0];
  const double y = cam_pos[1] + t * ray_base[1];
  const double r_sq = x * x + y * y;
  if (!std::isfinite(r_sq) || r_sq < min_r * min_r || r_sq > max_r * max_r) {
    return std::nullopt;
  }
  return Vec3{x, y, plane_z};
}

// Compute TCP hover XYZ so the eye-in-hand camera optical axis intersects target_xyz.
// Accounts for both wrist-camera mount offset and the 4-DOF natural wrist pitch via
// 3-step fixed-point refinement with solve_ik_4dof.
inline Vec3 compute_camera_centered_hover_xyz(
  const Vec3 & target_xyz,
  double hover_height_m,
  const ArmGeometry & geom = ArmGeometry(),
  const EyeInHandMount & mount = EyeInHandMount(),
  double target_pitch_rad = kPi,
  bool strict_vertical_pitch = false,
  double pitch_search_deg = 85.0) noexcept
{
  if (!std::isfinite(target_xyz[0]) || !std::isfinite(target_xyz[1]) ||
    !std::isfinite(target_xyz[2]) || !std::isfinite(hover_height_m))
  {
    return target_xyz;
  }
  const double r_tgt = std::sqrt(target_xyz[0] * target_xyz[0] + target_xyz[1] * target_xyz[1]);
  const double inv_r = (r_tgt > 1e-9) ? (1.0 / r_tgt) : 0.0;
  const double ux = (r_tgt > 1e-9) ? (target_xyz[0] * inv_r) : 1.0;
  const double uy = (r_tgt > 1e-9) ? (target_xyz[1] * inv_r) : 0.0;
  const double r_tcp = std::max(0.08, r_tgt + mount.xyz_wrist[0]);
  double hover_z = target_xyz[2] + hover_height_m;
  // Keep overhead hover strictly vertical (phi = pi -> zero parallax) whenever geometrically
  // reachable by capping hover_z just inside the l1 + l2 vertical-wrist reach envelope.
  const double max_reach = (geom.l1 + geom.l2) - 0.002;
  if (r_tcp < max_reach) {
    const double max_vertical_z =
      geom.z0 + std::sqrt(max_reach * max_reach - r_tcp * r_tcp) - geom.l3;
    const double min_safe_z = target_xyz[2] + 0.06;
    if (hover_z > max_vertical_z && max_vertical_z >= min_safe_z) {
      hover_z = max_vertical_z;
    }
  }
  Vec3 tcp{
    r_tcp * ux - mount.xyz_wrist[1] * (-uy),
    r_tcp * uy - mount.xyz_wrist[1] * ux,
    hover_z,
  };

  auto eval_hit = [&](const Vec3 & p, double & hx, double & hy) -> bool {
      auto q = solve_ik_4dof(
          p, geom, true, std::nullopt, target_pitch_rad, strict_vertical_pitch, pitch_search_deg);
      if (!q.has_value()) {return false;}
      const auto [cam_pos, r_opt] = eye_in_hand_camera_pose(*q, geom, mount);
      if (r_opt[2][2] >= -0.5) {return false;}
      const double t = (target_xyz[2] - cam_pos[2]) / r_opt[2][2];
      if (t <= 0.02 || t > 2.0) {return false;}
      hx = cam_pos[0] + t * r_opt[0][2];
      hy = cam_pos[1] + t * r_opt[1][2];
      return true;
    };

  constexpr double kEps = 1e-5;
  constexpr double kMaxStep = 0.10;
  Vec3 best_tcp = tcp;
  double best_err = std::numeric_limits<double>::infinity();
  for (int iter = 0; iter < 6; ++iter) {
    double hit_x = 0.0, hit_y = 0.0;
    if (!eval_hit(tcp, hit_x, hit_y)) {break;}
    const double err_x = target_xyz[0] - hit_x;
    const double err_y = target_xyz[1] - hit_y;
    const double err = std::hypot(err_x, err_y);
    if (err < best_err) {
      best_err = err;
      best_tcp = tcp;
    }
    if (err < 1e-9) {break;}
    double step_x = err_x;
    double step_y = err_y;
    double hx_dx = 0.0, hy_dx = 0.0, hx_dy = 0.0, hy_dy = 0.0;
    if (eval_hit(Vec3{tcp[0] + kEps, tcp[1], tcp[2]}, hx_dx, hy_dx) &&
      eval_hit(Vec3{tcp[0], tcp[1] + kEps, tcp[2]}, hx_dy, hy_dy))
    {
      const double j00 = (hx_dx - hit_x) / kEps;
      const double j10 = (hy_dx - hit_y) / kEps;
      const double j01 = (hx_dy - hit_x) / kEps;
      const double j11 = (hy_dy - hit_y) / kEps;
      const double det = j00 * j11 - j01 * j10;
      if (std::abs(det) > 1e-9) {
        step_x = (j11 * err_x - j01 * err_y) / det;
        step_y = (-j10 * err_x + j00 * err_y) / det;
      }
    }
    const double step_mag = std::hypot(step_x, step_y);
    if (!std::isfinite(step_mag) || step_mag < 1e-12) {break;}
    if (step_mag > kMaxStep) {
      const double scale = kMaxStep / step_mag;
      step_x *= scale;
      step_y *= scale;
    }
    tcp[0] += step_x;
    tcp[1] += step_y;
  }
  return best_tcp;
}

struct OverheadIbvsResult
{
  Vec3 target_xy_est{};
  Vec3 raw_target_xy_est{};
  double pixel_err = 0.0;
  double metric_err_m = 0.0;
  bool valid = false;
};

// Overhead Image-Based Visual Servoing (IBVS) step.
inline OverheadIbvsResult compute_overhead_ibvs_step(
  double u,
  double v,
  double est_plane_z,
  const Vec3 & cam_pos,
  const Mat3 & r_base_opt,
  const CameraIntrinsics & intr = CameraIntrinsics(),
  double gain = 0.85,
  double max_step_m = 0.06) noexcept
{
  OverheadIbvsResult out;
  if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(est_plane_z) ||
    !std::isfinite(cam_pos[2]) || !std::isfinite(r_base_opt[2][2]))
  {
    return out;
  }
  const double du = u - intr.cx();
  const double dv = v - intr.cy();
  out.pixel_err = std::hypot(du, dv);

  const double h = cam_pos[2] - est_plane_z;
  if (h <= 0.02 || r_base_opt[2][2] > -0.80) {
    return out;
  }

  auto hit = pixel_to_base_3d(u, v, est_plane_z, cam_pos, r_base_opt, intr, 0.03, 0.65);
  auto center_hit = pixel_to_base_3d(
      intr.cx(), intr.cy(), est_plane_z, cam_pos, r_base_opt, intr, 0.03, 0.65);
  if (!hit.has_value() || !center_hit.has_value()) {
    return out;
  }
  const double raw_dx = (*hit)[0] - (*center_hit)[0];
  const double raw_dy = (*hit)[1] - (*center_hit)[1];
  const double full_err = std::hypot(raw_dx, raw_dy);
  out.metric_err_m = full_err;
  out.raw_target_xy_est = Vec3{(*hit)[0], (*hit)[1], est_plane_z};

  const double damped_gain = std::isfinite(gain) ? std::clamp(gain, 0.1, 1.0) : 0.85;
  const double safe_max_step = (std::isfinite(max_step_m) && max_step_m > 0.0) ? max_step_m : 0.06;
  double dx = raw_dx * damped_gain;
  double dy = raw_dy * damped_gain;
  const double step = std::hypot(dx, dy);
  if (step > safe_max_step && step > 1e-9) {
    const double s = safe_max_step / step;
    dx *= s;
    dy *= s;
  }
  out.target_xy_est = Vec3{(*center_hit)[0] + dx, (*center_hit)[1] + dy, est_plane_z};
  out.valid = true;
  return out;
}

inline std::optional<double> estimate_height_from_oblique_ray(
  double u_oblique,
  double v_oblique,
  const Vec3 & cam_pos_oblique,
  const Mat3 & r_base_opt_oblique,
  const Vec3 & locked_xy,
  const CameraIntrinsics & intr = CameraIntrinsics(),
  double min_z = 0.024,
  double max_z = 0.120) noexcept
{
  if (!std::isfinite(u_oblique) || !std::isfinite(v_oblique) ||
    !std::isfinite(cam_pos_oblique[0]) || !std::isfinite(cam_pos_oblique[1]) ||
    !std::isfinite(cam_pos_oblique[2]) || !std::isfinite(locked_xy[0]) ||
    !std::isfinite(locked_xy[1]) || !std::isfinite(min_z) || !std::isfinite(max_z) ||
    min_z > max_z)
  {
    return std::nullopt;
  }
  const double inv_f = 1.0 / intr.fx();
  const Vec3 ray_opt{(u_oblique - intr.cx()) * inv_f, (v_oblique - intr.cy()) * inv_f, 1.0};
  const Vec3 ray_base = mat3_vec(r_base_opt_oblique, ray_opt);
  const double horiz_sq = ray_base[0] * ray_base[0] + ray_base[1] * ray_base[1];
  if (!std::isfinite(horiz_sq) || !std::isfinite(ray_base[2]) ||
    horiz_sq < 0.04 || ray_base[2] >= -1e-4)
  {
    return std::nullopt;
  }
  const double dx = locked_xy[0] - cam_pos_oblique[0];
  const double dy = locked_xy[1] - cam_pos_oblique[1];
  const double t = (dx * ray_base[0] + dy * ray_base[1]) / horiz_sq;
  if (!std::isfinite(t) || t <= 0.05 || t > 2.0) {
    return std::nullopt;
  }
  const double miss_x = cam_pos_oblique[0] + t * ray_base[0] - locked_xy[0];
  const double miss_y = cam_pos_oblique[1] + t * ray_base[1] - locked_xy[1];
  if (!std::isfinite(miss_x) || !std::isfinite(miss_y) || std::hypot(miss_x, miss_y) > 0.025) {
    return std::nullopt;
  }
  const double z_est = cam_pos_oblique[2] + t * ray_base[2];
  if (!std::isfinite(z_est) || z_est < min_z - 0.02 || z_est > max_z + 0.03) {
    return std::nullopt;
  }
  return std::clamp(z_est, min_z, max_z);
}

inline double compute_safe_grasp_z_from_top(
  double z_top_m,
  double wrist_clearance_m = 0.036,
  double min_grasp_z = 0.026,
  double max_grasp_z = 0.068,
  double floor_z_m = 0.0) noexcept
{
  const double lo = (std::isfinite(min_grasp_z) && std::isfinite(max_grasp_z)) ?
    std::min(min_grasp_z, max_grasp_z) : 0.026;
  const double hi = (std::isfinite(min_grasp_z) && std::isfinite(max_grasp_z)) ?
    std::max(min_grasp_z, max_grasp_z) : 0.068;
  if (!std::isfinite(z_top_m) || !std::isfinite(wrist_clearance_m) || !std::isfinite(floor_z_m)) {
    return lo;
  }
  // Compute midpoint relative to floor_z_m so elevated mobile arm bases (floor_z_m < 0)
  // compute the true physical object center instead of halving a negative coordinate.
  const double midpoint_z = floor_z_m + 0.5 * (z_top_m - floor_z_m);
  const double desired = std::max(midpoint_z, z_top_m - wrist_clearance_m);
  return std::clamp(desired, lo, hi);
}

inline bool is_detection_clean(
  double cx,
  double cy,
  double w,
  double h,
  int img_w = 640,
  int img_h = 480,
  double border_px = 6.0) noexcept
{
  if (img_w <= 0 || img_h <= 0 || !std::isfinite(cx) || !std::isfinite(cy) ||
    !std::isfinite(w) || !std::isfinite(h) || !std::isfinite(border_px) ||
    w < 0.0 || h < 0.0)
  {
    return false;
  }
  const double x1 = cx - 0.5 * w;
  const double x2 = cx + 0.5 * w;
  const double y1 = cy - 0.5 * h;
  const double y2 = cy + 0.5 * h;
  return x1 >= border_px && y1 >= border_px &&
         x2 <= static_cast<double>(img_w) - border_px &&
         y2 <= static_cast<double>(img_h) - border_px;
}

inline double detection_quality_weight(
  double cx,
  double cy,
  double w,
  double h,
  double score,
  int img_w = 640,
  int img_h = 480,
  double border_px = 6.0) noexcept
{
  if (img_w <= 0 || img_h <= 0 || !std::isfinite(cx) || !std::isfinite(cy) ||
    !std::isfinite(w) || !std::isfinite(h) || !std::isfinite(score))
  {
    return 0.02;
  }
  const double half_w = 0.5 * static_cast<double>(img_w);
  const double half_h = 0.5 * static_cast<double>(img_h);
  const double nx = (cx - half_w) / half_w;
  const double ny = (cy - half_h) / half_h;
  const double radial_factor = 1.0 / (1.0 + 1.5 * (nx * nx + ny * ny));
  const bool clean = is_detection_clean(cx, cy, w, h, img_w, img_h, border_px);
  const double border_factor = clean ? 1.0 : 0.12;
  return std::max(0.02, std::clamp(score, 0.1, 1.0) * radial_factor * border_factor);
}

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__EYE_IN_HAND_KINEMATICS_HPP_
