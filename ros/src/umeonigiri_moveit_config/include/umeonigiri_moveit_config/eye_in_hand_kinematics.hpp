#ifndef UMEONIGIRI_MOVEIT_CONFIG__EYE_IN_HAND_KINEMATICS_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__EYE_IN_HAND_KINEMATICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <utility>

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"

namespace umeonigiri_grasp
{

using Mat3 = std::array<std::array<double, 3>, 3>;

struct CameraIntrinsics
{
  int width = 640;
  int height = 480;
  double hfov_rad = 1.047;

  double fx() const noexcept
  {
    return static_cast<double>(width) / (2.0 * std::tan(hfov_rad * 0.5));
  }
  double fy() const noexcept {return fx();}
  double cx() const noexcept {return (static_cast<double>(width) - 1.0) * 0.5;}
  double cy() const noexcept {return (static_cast<double>(height) - 1.0) * 0.5;}
};

struct EyeInHandMount
{
  Vec3 xyz_wrist = {-0.045, 0.0, 0.030};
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
  const double inv_f = 1.0 / intr.fx();
  const Vec3 ray_opt{(u - intr.cx()) * inv_f, (v - intr.cy()) * inv_f, 1.0};
  const Vec3 ray_base = mat3_vec(r_base_opt, ray_opt);
  if (ray_base[2] >= -1e-4) {
    return std::nullopt;
  }
  const double t = (plane_z - cam_pos[2]) / ray_base[2];
  if (t <= 0.02 || t > 3.0) {
    return std::nullopt;
  }
  const double x = cam_pos[0] + t * ray_base[0];
  const double y = cam_pos[1] + t * ray_base[1];
  const double r_sq = x * x + y * y;
  if (r_sq < min_r * min_r || r_sq > max_r * max_r) {
    return std::nullopt;
  }
  return Vec3{x, y, plane_z};
}

// Compute TCP hover XYZ so the eye-in-hand camera optical center sits directly
// above target_xyz when the wrist points straight down (pitch = pi).
inline Vec3 compute_camera_centered_hover_xyz(
  const Vec3 & target_xyz,
  double hover_height_m,
  const ArmGeometry & /*geom*/ = ArmGeometry(),
  const EyeInHandMount & mount = EyeInHandMount()) noexcept
{
  const double r_tgt = std::sqrt(target_xyz[0] * target_xyz[0] + target_xyz[1] * target_xyz[1]);
  const double inv_r = (r_tgt > 1e-9) ? (1.0 / r_tgt) : 0.0;
  const double ux = (r_tgt > 1e-9) ? (target_xyz[0] * inv_r) : 1.0;
  const double uy = (r_tgt > 1e-9) ? (target_xyz[1] * inv_r) : 0.0;
  // When wrist pitch = pi, wrist +X points along -radial, so mount.xyz_wrist[0] (-0.045)
  // places the camera at +0.045 m outward along +radial relative to TCP.
  // Therefore, to center camera over r_tgt, TCP radial distance is r_tgt + mount.xyz_wrist[0].
  const double r_tcp = std::max(0.08, r_tgt + mount.xyz_wrist[0]);
  const double z_tcp = target_xyz[2] + hover_height_m;
  return Vec3{r_tcp * ux, r_tcp * uy, z_tcp};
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
  const double x1 = cx - 0.5 * w;
  const double x2 = cx + 0.5 * w;
  const double y1 = cy - 0.5 * h;
  const double y2 = cy + 0.5 * h;
  return  x1 >= border_px && y1 >= border_px &&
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
  const double nx = (cx - 0.5 * static_cast<double>(img_w)) / (0.5 * static_cast<double>(img_w));
  const double ny = (cy - 0.5 * static_cast<double>(img_h)) / (0.5 * static_cast<double>(img_h));
  const double radial_factor = 1.0 / (1.0 + 1.5 * (nx * nx + ny * ny));
  const bool clean = is_detection_clean(cx, cy, w, h, img_w, img_h, border_px);
  const double border_factor = clean ? 1.0 : 0.12;
  return std::max(0.02, std::clamp(score, 0.1, 1.0) * radial_factor * border_factor);
}

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__EYE_IN_HAND_KINEMATICS_HPP_
