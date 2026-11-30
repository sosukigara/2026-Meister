#!/usr/bin/env python3
"""Eye-in-hand camera kinematics and 3D target projection for the 4-DOF arm."""

from dataclasses import dataclass, field
import math
from typing import Optional, Tuple

from arm_ik_4dof import ArmGeometry
import numpy as np

Mat3 = Tuple[
    Tuple[float, float, float],
    Tuple[float, float, float],
    Tuple[float, float, float],
]
Vec3 = Tuple[float, float, float]


def _rpy_to_flat(roll: float, pitch: float, yaw: float) -> Tuple[float, ...]:
    """Return flattened 3x3 URDF fixed-axis XYZ rotation Rz(yaw)*Ry(pitch)*Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp, cp * sr, cp * cr,
    )


@dataclass(frozen=True)
class EyeInHandMount:
    """Fixed camera extrinsics relative to virtual_arm_wrist_link."""

    xyz_wrist: Tuple[float, float, float] = (-0.045, 0.0, 0.030)
    rpy_wrist: Tuple[float, float, float] = (0.0, -math.pi * 0.5, 0.0)
    _rmat_flat: Tuple[float, ...] = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        """Precompute wrist->camera rotation matrix once."""
        object.__setattr__(self, '_rmat_flat', _rpy_to_flat(*self.rpy_wrist))


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera resolution and horizontal field of view."""

    width: int = 640
    height: int = 480
    hfov_rad: float = 1.047
    fx: float = field(init=False)
    fy: float = field(init=False)
    cx: float = field(init=False)
    cy: float = field(init=False)
    inv_fx: float = field(init=False, repr=False, compare=False)
    inv_fy: float = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        """Precompute focal lengths and principal point once."""
        f_val = (self.width * 0.5) / math.tan(max(0.1, self.hfov_rad) * 0.5)
        object.__setattr__(self, 'fx', f_val)
        object.__setattr__(self, 'fy', f_val)
        object.__setattr__(self, 'cx', self.width * 0.5)
        object.__setattr__(self, 'cy', self.height * 0.5)
        object.__setattr__(self, 'inv_fx', 1.0 / f_val)
        object.__setattr__(self, 'inv_fy', 1.0 / f_val)


def _camera_pose_flat(
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry,
    mount: EyeInHandMount,
) -> Tuple[float, float, float, float, float, float, float, float, float, float, float, float]:
    """Zero-allocation unrolled camera position + 3x3 rotation in base frame."""
    j1, j2, j3, j4 = joints
    a1 = j2
    a2 = j2 + j3
    a3 = a2 + j4

    cj1, sj1 = math.cos(j1), math.sin(j1)
    ca3, sa3 = math.cos(a3), math.sin(a3)

    r_wrist = geom.l1 * math.sin(a1) + geom.l2 * math.sin(a2)
    z_wrist = geom.z0 + geom.l1 * math.cos(a1) + geom.l2 * math.cos(a2)

    # R_base_wrist = Rz(j1) * Ry(a3)
    w00 = cj1 * ca3
    w01 = -sj1
    w02 = cj1 * sa3
    w10 = sj1 * ca3
    w11 = cj1
    w12 = sj1 * sa3
    w20 = -sa3
    w22 = ca3

    ox, oy, oz = mount.xyz_wrist
    px = r_wrist * cj1 + w00 * ox + w01 * oy + w02 * oz
    py = r_wrist * sj1 + w10 * ox + w11 * oy + w12 * oz
    pz = z_wrist + w20 * ox + w22 * oz

    m00, m01, m02, m10, m11, m12, m20, m21, m22 = mount._rmat_flat
    r00 = w00 * m00 + w01 * m10 + w02 * m20
    r01 = w00 * m01 + w01 * m11 + w02 * m21
    r02 = w00 * m02 + w01 * m12 + w02 * m22
    r10 = w10 * m00 + w11 * m10 + w12 * m20
    r11 = w10 * m01 + w11 * m11 + w12 * m21
    r12 = w10 * m02 + w11 * m12 + w12 * m22
    r20 = w20 * m00 + w22 * m20
    r21 = w20 * m01 + w22 * m21
    r22 = w20 * m02 + w22 * m22
    return (px, py, pz, r00, r01, r02, r10, r11, r12, r20, r21, r22)


def eye_in_hand_camera_pose(
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry = ArmGeometry(),
    mount: EyeInHandMount = EyeInHandMount(),
) -> Tuple[Vec3, Mat3]:
    """Compute eye-in-hand camera (position, rotation) in arm base frame."""
    px, py, pz, r00, r01, r02, r10, r11, r12, r20, r21, r22 = _camera_pose_flat(
        joints, geom, mount
    )
    return (
        (px, py, pz),
        ((r00, r01, r02), (r10, r11, r12), (r20, r21, r22)),
    )


def pixel_to_base_3d(
    u: float,
    v: float,
    joints: Tuple[float, float, float, float],
    plane_z: float,
    intrinsics: CameraIntrinsics = CameraIntrinsics(),
    geom: ArmGeometry = ArmGeometry(),
    mount: EyeInHandMount = EyeInHandMount(),
) -> Optional[Vec3]:
    """Intersect an eye-in-hand camera pixel ray with horizontal plane z=plane_z."""
    px, py, pz, r00, r01, r02, r10, r11, r12, r20, r21, r22 = _camera_pose_flat(
        joints, geom, mount
    )
    ry = -(u - intrinsics.cx) * intrinsics.inv_fx
    rz = -(v - intrinsics.cy) * intrinsics.inv_fy
    dz = r20 + r21 * ry + r22 * rz
    if dz >= -1e-4:
        return None
    t = (plane_z - pz) / dz
    if t <= 0.0:
        return None
    dx = r00 + r01 * ry + r02 * rz
    dy = r10 + r11 * ry + r12 * rz
    return (px + t * dx, py + t * dy, plane_z)


def pixels_to_base_3d_batch(
    uv_array: np.ndarray,
    joints: Tuple[float, float, float, float],
    plane_z: float,
    intrinsics: CameraIntrinsics = CameraIntrinsics(),
    geom: ArmGeometry = ArmGeometry(),
    mount: EyeInHandMount = EyeInHandMount(),
) -> Tuple[np.ndarray, np.ndarray]:
    """Vectorized projection of (N, 2) pixels onto z=plane_z -> (pts (N,3), valid (N,))."""
    uv = np.asarray(uv_array, dtype=np.float64)
    if uv.ndim == 1:
        uv = uv.reshape(1, 2)
    px, py, pz, r00, r01, r02, r10, r11, r12, r20, r21, r22 = _camera_pose_flat(
        joints, geom, mount
    )
    ry = -(uv[:, 0] - intrinsics.cx) * intrinsics.inv_fx
    rz = -(uv[:, 1] - intrinsics.cy) * intrinsics.inv_fy
    dx = r00 + r01 * ry + r02 * rz
    dy = r10 + r11 * ry + r12 * rz
    dz = r20 + r21 * ry + r22 * rz
    valid = dz < -1e-4
    safe_dz = np.where(valid, dz, -1.0)
    t = (plane_z - pz) / safe_dz
    valid = valid & (t > 0.0)
    pts = np.empty((uv.shape[0], 3), dtype=np.float64)
    pts[:, 0] = px + t * dx
    pts[:, 1] = py + t * dy
    pts[:, 2] = plane_z
    return pts, valid


def project_base_3d_to_pixel(
    point_base: Vec3,
    joints: Tuple[float, float, float, float],
    intrinsics: CameraIntrinsics = CameraIntrinsics(),
    geom: ArmGeometry = ArmGeometry(),
    mount: EyeInHandMount = EyeInHandMount(),
) -> Optional[Tuple[float, float]]:
    """Project a 3D point in base frame into eye-in-hand pixel coordinates (u, v)."""
    px, py, pz, r00, r01, r02, r10, r11, r12, r20, r21, r22 = _camera_pose_flat(
        joints, geom, mount
    )
    rx = point_base[0] - px
    ry = point_base[1] - py
    rz = point_base[2] - pz
    cx_cam = r00 * rx + r10 * ry + r20 * rz
    if cx_cam <= 1e-4:
        return None
    cy_cam = r01 * rx + r11 * ry + r21 * rz
    cz_cam = r02 * rx + r12 * ry + r22 * rz
    inv_x = 1.0 / cx_cam
    return (
        intrinsics.cx - cy_cam * inv_x * intrinsics.fx,
        intrinsics.cy - cz_cam * inv_x * intrinsics.fy,
    )


def compute_camera_centered_hover_xyz(
    target_xyz: Vec3,
    hover_height_m: float = 0.16,
    tip_pitch_rad: float = math.pi,
    mount: EyeInHandMount = EyeInHandMount(),
) -> Vec3:
    """
    Compute TCP hover pose that centers the eye-in-hand camera directly over target.

    When wrist points straight down (tip_pitch=pi), a camera mounted at
    xyz_wrist=(-0.045, 0, 0.030) sits +0.045 m radially ahead of the wrist.
    Shifting the TCP radially inward by that offset places the target at the
    image center (u=cx, v=cy), preventing bottom-edge clipping and jaw occlusion.
    """
    tx, ty, tz = target_xyz
    r_xy = math.hypot(tx, ty)
    if r_xy < 1e-6:
        return (tx, ty, tz + hover_height_m)
    ux = tx / r_xy
    uy = ty / r_xy
    # Radial offset of camera relative to wrist at pitch = tip_pitch_rad.
    ca = math.cos(tip_pitch_rad)
    sa = math.sin(tip_pitch_rad)
    cam_r_offset = ca * mount.xyz_wrist[0] + sa * mount.xyz_wrist[2]
    cam_y_offset = mount.xyz_wrist[1]
    # Shift TCP so camera optical axis passes through (tx, ty).
    tcp_x = tx - cam_r_offset * ux + cam_y_offset * uy
    tcp_y = ty - cam_r_offset * uy - cam_y_offset * ux
    return (tcp_x, tcp_y, tz + hover_height_m)


def is_detection_clean(
    cx: float,
    cy: float,
    width: float,
    height: float,
    image_width: int = 640,
    image_height: int = 480,
    border_margin_px: float = 6.0,
    min_aspect: float = 0.35,
    max_aspect: float = 2.85,
) -> bool:
    """Reject detections clipped by image borders or severely occluded into thin slivers."""
    if width <= 4.0 or height <= 4.0:
        return False
    half_w = width * 0.5
    half_h = height * 0.5
    if (
        (cx - half_w) <= border_margin_px
        or (cx + half_w) >= (image_width - border_margin_px)
        or (cy - half_h) <= border_margin_px
        or (cy + half_h) >= (image_height - border_margin_px)
    ):
        return False
    aspect = width / height
    return min_aspect <= aspect <= max_aspect


def detection_quality_weight(
    cx: float,
    cy: float,
    width: float,
    height: float,
    score: float,
    cam_height_m: float,
    image_width: int = 640,
    image_height: int = 480,
) -> float:
    """Score detection reliability in (0, 1] favoring centered, unclipped, close views."""
    clean = is_detection_clean(cx, cy, width, height, image_width, image_height)
    # Border-clipped detections get heavily down-weighted rather than trusted equally.
    border_factor = 1.0 if clean else 0.08
    dx = (cx - image_width * 0.5) / max(1.0, image_width * 0.5)
    dy = (cy - image_height * 0.5) / max(1.0, image_height * 0.5)
    center_factor = 1.0 / (1.0 + 1.5 * (dx * dx + dy * dy))
    range_factor = 1.0 / max(0.04, cam_height_m * cam_height_m)
    return max(1e-4, float(score) * border_factor * center_factor * min(25.0, range_factor))
