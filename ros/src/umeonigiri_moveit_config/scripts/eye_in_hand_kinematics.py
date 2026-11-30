#!/usr/bin/env python3
"""Eye-in-hand camera kinematics and 3D target projection for the 4-DOF arm."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from arm_ik_4dof import ArmGeometry


@dataclass(frozen=True)
class EyeInHandMount:
    """Fixed camera extrinsics relative to virtual_arm_wrist_link."""

    xyz_wrist: Tuple[float, float, float] = (-0.045, 0.0, 0.030)
    rpy_wrist: Tuple[float, float, float] = (0.0, -math.pi * 0.5, 0.0)


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera resolution and horizontal field of view."""

    width: int = 640
    height: int = 480
    hfov_rad: float = 1.047

    @property
    def fx(self) -> float:
        """Horizontal focal length in pixels."""
        return (self.width * 0.5) / math.tan(max(0.1, self.hfov_rad) * 0.5)

    @property
    def fy(self) -> float:
        """Vertical focal length in pixels (square pixel assumption)."""
        return self.fx

    @property
    def cx(self) -> float:
        """Principal point x in pixels."""
        return self.width * 0.5

    @property
    def cy(self) -> float:
        """Principal point y in pixels."""
        return self.height * 0.5


Mat3 = Tuple[
    Tuple[float, float, float],
    Tuple[float, float, float],
    Tuple[float, float, float],
]
Vec3 = Tuple[float, float, float]


def _rot_x(a: float) -> Mat3:
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(a: float) -> Mat3:
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(a: float) -> Mat3:
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mat_mul(a: Mat3, b: Mat3) -> Mat3:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )  # type: ignore[return-value]


def _mat_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _rpy_to_mat(roll: float, pitch: float, yaw: float) -> Mat3:
    """URDF fixed-axis XYZ (R = Rz(yaw) * Ry(pitch) * Rx(roll))."""
    return _mat_mul(_rot_z(yaw), _mat_mul(_rot_y(pitch), _rot_x(roll)))


def eye_in_hand_camera_pose(
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry = ArmGeometry(),
    mount: EyeInHandMount = EyeInHandMount(),
) -> Tuple[Vec3, Mat3]:
    """Compute eye-in-hand camera (position, rotation) in arm base frame."""
    j1, j2, j3, j4 = joints
    a1 = j2
    a2 = j2 + j3
    a3 = j2 + j3 + j4

    # Wrist origin in base frame (at J4).
    r_wrist = geom.l1 * math.sin(a1) + geom.l2 * math.sin(a2)
    z_wrist = geom.z0 + geom.l1 * math.cos(a1) + geom.l2 * math.cos(a2)
    p_wrist: Vec3 = (r_wrist * math.cos(j1), r_wrist * math.sin(j1), z_wrist)

    # Wrist orientation: Rz(j1) * Ry(a3).
    r_base_wrist = _mat_mul(_rot_z(j1), _rot_y(a3))

    # Camera pose in base frame.
    offset_base = _mat_vec(r_base_wrist, mount.xyz_wrist)
    p_cam: Vec3 = (
        p_wrist[0] + offset_base[0],
        p_wrist[1] + offset_base[1],
        p_wrist[2] + offset_base[2],
    )
    r_wrist_cam = _rpy_to_mat(*mount.rpy_wrist)
    r_base_cam = _mat_mul(r_base_wrist, r_wrist_cam)
    return p_cam, r_base_cam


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
    p_cam, r_base_cam = eye_in_hand_camera_pose(joints, geom, mount)

    # Gazebo/ROS camera link frame: +X optical forward, +Y left, +Z up.
    ray_cam: Vec3 = (
        1.0,
        -(u - intrinsics.cx) / intrinsics.fx,
        -(v - intrinsics.cy) / intrinsics.fy,
    )
    dir_base = _mat_vec(r_base_cam, ray_cam)
    if dir_base[2] >= -1e-4:
        return None

    t = (plane_z - p_cam[2]) / dir_base[2]
    if t <= 0.0:
        return None

    return (
        p_cam[0] + t * dir_base[0],
        p_cam[1] + t * dir_base[1],
        plane_z,
    )


def project_base_3d_to_pixel(
    point_base: Vec3,
    joints: Tuple[float, float, float, float],
    intrinsics: CameraIntrinsics = CameraIntrinsics(),
    geom: ArmGeometry = ArmGeometry(),
    mount: EyeInHandMount = EyeInHandMount(),
) -> Optional[Tuple[float, float]]:
    """Project a 3D point in base frame into eye-in-hand pixel coordinates (u, v)."""
    p_cam, r_base_cam = eye_in_hand_camera_pose(joints, geom, mount)
    rel: Vec3 = (
        point_base[0] - p_cam[0],
        point_base[1] - p_cam[1],
        point_base[2] - p_cam[2],
    )
    # R_cam_base = R_base_cam^T.
    px = r_base_cam[0][0] * rel[0] + r_base_cam[1][0] * rel[1] + r_base_cam[2][0] * rel[2]
    py = r_base_cam[0][1] * rel[0] + r_base_cam[1][1] * rel[1] + r_base_cam[2][1] * rel[2]
    pz = r_base_cam[0][2] * rel[0] + r_base_cam[1][2] * rel[1] + r_base_cam[2][2] * rel[2]
    if px <= 1e-4:
        return None
    u = intrinsics.cx - (py / px) * intrinsics.fx
    v = intrinsics.cy - (pz / px) * intrinsics.fy
    return (u, v)
