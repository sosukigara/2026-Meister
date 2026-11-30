#!/usr/bin/env python3
"""Pure geometry, configuration and perception helpers for eye-in-hand grasping."""

from dataclasses import dataclass
import math
import os
import sys
from typing import Dict, Optional, Sequence, Set, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik_4dof import ArmGeometry, solve_ik_4dof  # noqa: E402
from eye_in_hand_kinematics import (  # noqa: E402
    CameraIntrinsics,
    EyeInHandMount,
    pixel_to_base_3d,
)


DEFAULT_TARGET_GRASP_Z: Dict[str, float] = {
    'grasp_red_can': 0.046,
    'grasp_green_bottle': 0.050,
    'grasp_orange_ball': 0.030,
}


@dataclass(frozen=True)
class DetectionItem:
    """Normalized 2D object detection from vision_msgs/Detection2DArray."""

    label: str
    class_id: str
    score: float
    cx: float
    cy: float
    width: float
    height: float


@dataclass(frozen=True)
class CameraConfig:
    """Camera intrinsics and eye-in-hand (or static fallback) extrinsics."""

    width: int = 640
    height: int = 480
    hfov_rad: float = 1.047
    eye_in_hand: bool = True
    wrist_xyz: Tuple[float, float, float] = (-0.045, 0.0, 0.030)
    wrist_rpy: Tuple[float, float, float] = (0.0, -math.pi * 0.5, 0.0)
    # Legacy fixed-camera fallback (used only when eye_in_hand=False).
    xyz: Tuple[float, float, float] = (0.10, 0.0, 0.32)
    pitch_rad: float = 0.45


@dataclass(frozen=True)
class GraspConfig:
    """Workspace, grasp heights, visual-alignment, and posture targets."""

    grasp_plane_z: float = 0.046
    approach_height_m: float = 0.12
    lift_height_m: float = 0.17
    tip_pitch_rad: float = math.pi
    pitch_search_deg: float = 25.0
    workspace_min_r: float = 0.16
    workspace_max_r: float = 0.35
    gripper_open_m: float = 0.04
    gripper_close_m: float = 0.0
    visual_align_enabled: bool = True
    align_tolerance_m: float = 0.010
    max_align_iters: int = 2
    align_settle_sec: float = 0.45
    mission_target_count: int = 3
    look_floor_joints: Tuple[float, float, float, float] = (0.0, -0.35, 1.55, 1.65)
    drop_joints: Tuple[float, float, float, float] = (1.571, 0.466, 1.437, 1.239)
    stow_joints: Tuple[float, float, float, float] = (0.0, -0.80, 1.50, 0.90)


@dataclass(frozen=True)
class GraspPlan:
    """Verified joint-space waypoints for a full pick-and-place cycle."""

    target_xyz: Tuple[float, float, float]
    pre_grasp_xyz: Tuple[float, float, float]
    lift_xyz: Tuple[float, float, float]
    pre_grasp_joints: Tuple[float, float, float, float]
    grasp_joints: Tuple[float, float, float, float]
    lift_joints: Tuple[float, float, float, float]
    drop_joints: Tuple[float, float, float, float]
    stow_joints: Tuple[float, float, float, float]


class StabilityGate:
    """Require consecutive spatially consistent frames before locking target."""

    def __init__(self, required_frames: int = 4, max_pixel_jump: float = 35.0) -> None:
        """Initialize stability gate thresholds."""
        self.required_frames = max(1, int(required_frames))
        self.max_pixel_jump = float(max_pixel_jump)
        self._count = 0
        self._last_label = ''
        self._last_cx = 0.0
        self._last_cy = 0.0

    def reset(self) -> None:
        """Reset consecutive detection counter."""
        self._count = 0
        self._last_label = ''

    def update(self, item: Optional[DetectionItem]) -> Tuple[bool, int]:
        """Feed a frame's selected detection and return (locked, streak_count)."""
        if item is None:
            self.reset()
            return False, 0

        if self._count > 0 and item.label == self._last_label:
            dist = math.hypot(item.cx - self._last_cx, item.cy - self._last_cy)
            if dist <= self.max_pixel_jump:
                self._count += 1
            else:
                self._count = 1
        else:
            self._count = 1

        self._last_label = item.label
        self._last_cx = item.cx
        self._last_cy = item.cy
        return self._count >= self.required_frames, self._count


def select_grasp_candidate(
    detections: Sequence[DetectionItem],
    target_classes: Sequence[str],
    min_confidence: float = 0.35,
    max_width_ratio: float = 0.65,
    image_width: int = 640,
    preferred_label: str = '',
    exclude_labels: Optional[Set[str]] = None,
) -> Optional[DetectionItem]:
    """Select highest-confidence unpicked detection within size and class limits."""
    allowed = {cls.strip().lower() for cls in target_classes if cls.strip()}
    excluded = {lbl.strip().lower() for lbl in (exclude_labels or set())}
    pref_key = preferred_label.strip().lower()
    img_w = max(1.0, float(image_width))
    best: Optional[DetectionItem] = None

    for det in detections:
        if det.score < min_confidence:
            continue
        if det.width / img_w > max_width_ratio:
            continue
        label_key = det.label.strip().lower()
        id_key = det.class_id.strip().lower()
        if label_key in excluded:
            continue
        if allowed and label_key not in allowed and id_key not in allowed:
            continue
        if pref_key and label_key == pref_key:
            return det
        if best is None or det.score > best.score:
            best = det
    return best


def resolve_target_grasp_z(
    label: str,
    default_z: float,
    overrides: Optional[Dict[str, float]] = None,
) -> float:
    """Return object-specific grasp center height [m] when known."""
    table = overrides if overrides is not None else DEFAULT_TARGET_GRASP_Z
    return float(table.get(label.strip().lower(), default_z))


def pixel_to_arm_base_3d(
    u: float,
    v: float,
    cam: CameraConfig,
    plane_z: float,
    min_r: float = 0.16,
    max_r: float = 0.35,
    joints: Optional[Tuple[float, float, float, float]] = None,
    geom: ArmGeometry = ArmGeometry(),
    clamp_to_workspace: bool = False,
) -> Optional[Tuple[float, float, float]]:
    """Project a camera pixel onto z=plane_z using live eye-in-hand FK or static pose."""
    if cam.eye_in_hand and joints is not None:
        intrinsics = CameraIntrinsics(
            width=cam.width, height=cam.height, hfov_rad=cam.hfov_rad
        )
        mount = EyeInHandMount(xyz_wrist=cam.wrist_xyz, rpy_wrist=cam.wrist_rpy)
        pt = pixel_to_base_3d(u, v, joints, plane_z, intrinsics, geom, mount)
        if pt is None:
            return None
        x, y, _ = pt
    else:
        fx = (cam.width * 0.5) / math.tan(max(0.1, cam.hfov_rad) * 0.5)
        fy = fx
        cx = cam.width * 0.5
        cy = cam.height * 0.5
        ray_x = 1.0
        ray_y = -(u - cx) / fx
        ray_z = -(v - cy) / fy
        cp = math.cos(cam.pitch_rad)
        sp = math.sin(cam.pitch_rad)
        dir_x = cp * ray_x + sp * ray_z
        dir_y = ray_y
        dir_z = -sp * ray_x + cp * ray_z
        if dir_z >= -1e-4:
            return None
        t = (plane_z - cam.xyz[2]) / dir_z
        if t <= 0.0:
            return None
        x = cam.xyz[0] + t * dir_x
        y = cam.xyz[1] + t * dir_y

    r = math.hypot(x, y)
    if r < min_r or r > max_r:
        if not clamp_to_workspace:
            return None
        if r < 1e-6:
            return (min_r, 0.0, plane_z)
        clamped_r = max(min_r, min(max_r, r))
        scale = clamped_r / r
        return (x * scale, y * scale, plane_z)
    return (x, y, plane_z)


def build_grasp_plan(
    target_xyz: Tuple[float, float, float],
    cfg: GraspConfig,
    geom: ArmGeometry = ArmGeometry(),
) -> Optional[GraspPlan]:
    """Compute analytically verified IK waypoints for a pick-and-place cycle."""
    tx, ty, tz = target_xyz
    pre_xyz = (tx, ty, tz + cfg.approach_height_m)
    lift_xyz = (tx, ty, tz + cfg.lift_height_m)

    q_pre = solve_ik_4dof(
        pre_xyz[0],
        pre_xyz[1],
        pre_xyz[2],
        cfg.tip_pitch_rad,
        geom,
        pitch_search_deg=cfg.pitch_search_deg,
    )
    q_grasp = solve_ik_4dof(
        tx,
        ty,
        tz,
        cfg.tip_pitch_rad,
        geom,
        pitch_search_deg=cfg.pitch_search_deg,
    )
    q_lift = solve_ik_4dof(
        lift_xyz[0],
        lift_xyz[1],
        lift_xyz[2],
        cfg.tip_pitch_rad,
        geom,
        pitch_search_deg=cfg.pitch_search_deg,
    )
    if q_pre is None or q_grasp is None or q_lift is None:
        return None

    return GraspPlan(
        target_xyz=target_xyz,
        pre_grasp_xyz=pre_xyz,
        lift_xyz=lift_xyz,
        pre_grasp_joints=q_pre,
        grasp_joints=q_grasp,
        lift_joints=q_lift,
        drop_joints=cfg.drop_joints,
        stow_joints=cfg.stow_joints,
    )
