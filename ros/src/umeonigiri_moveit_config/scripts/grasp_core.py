#!/usr/bin/env python3
"""Pure geometry, configuration, robust multi-frame fusion, and perception helpers."""

from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
import math
import os
import sys
from typing import Deque, Dict, Optional, Sequence, Set, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik_4dof import ArmGeometry, solve_ik_4dof  # noqa: E402
from eye_in_hand_kinematics import (  # noqa: E402
    CameraIntrinsics,
    compute_camera_centered_hover_xyz,
    detection_quality_weight,
    eye_in_hand_camera_pose,
    EyeInHandMount,
    is_detection_clean,
    pixel_to_base_3d,
)


DEFAULT_TARGET_GRASP_Z: Dict[str, float] = {
    'grasp_red_can': 0.045,
    'grasp_green_bottle': 0.050,
    'grasp_orange_ball': 0.028,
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

    def to_intrinsics(self) -> CameraIntrinsics:
        """Build cached CameraIntrinsics from this configuration."""
        return CameraIntrinsics(
            width=self.width, height=self.height, hfov_rad=self.hfov_rad
        )

    def to_mount(self) -> EyeInHandMount:
        """Build cached EyeInHandMount from this configuration."""
        return EyeInHandMount(xyz_wrist=self.wrist_xyz, rpy_wrist=self.wrist_rpy)


@dataclass(frozen=True)
class GraspConfig:
    """Workspace, grasp heights, visual-alignment, and posture targets."""

    grasp_plane_z: float = 0.045
    approach_height_m: float = 0.12
    inspect_height_m: float = 0.16
    lift_height_m: float = 0.17
    tip_pitch_rad: float = math.pi
    pitch_search_deg: float = 25.0
    workspace_min_r: float = 0.15
    workspace_max_r: float = 0.36
    gripper_open_m: float = 0.04
    gripper_close_m: float = 0.0
    visual_align_enabled: bool = True
    align_tolerance_m: float = 0.005
    max_align_iters: int = 2
    align_settle_sec: float = 0.15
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
    inspect_xyz: Optional[Tuple[float, float, float]] = None
    inspect_joints: Optional[Tuple[float, float, float, float]] = None


class StabilityGate:
    """Require consecutive spatially consistent frames before locking target."""

    def __init__(self, required_frames: int = 2, max_pixel_jump: float = 35.0) -> None:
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


class JointStateInterpolator:
    """Timestamp-synchronized O(log N) linear joint-state interpolator."""

    def __init__(self, max_samples: int = 256) -> None:
        """Initialize fixed-capacity timestamped joint buffer."""
        self._stamps: Deque[float] = deque(maxlen=max_samples)
        self._joints: Deque[Tuple[float, float, float, float]] = deque(maxlen=max_samples)

    def push(self, stamp_sec: float, joints: Tuple[float, float, float, float]) -> None:
        """Record a joint-state sample at monotonic/ROS timestamp [s]."""
        if self._stamps and stamp_sec < self._stamps[-1]:
            # Clock reset (e.g., sim restart); clear stale history.
            self._stamps.clear()
            self._joints.clear()
        self._stamps.append(stamp_sec)
        self._joints.append(joints)

    def lookup(
        self,
        stamp_sec: float,
        fallback: Tuple[float, float, float, float],
        max_extrap_sec: float = 0.15,
    ) -> Tuple[float, float, float, float]:
        """Interpolate joint angles at stamp_sec, falling back cleanly if empty."""
        n = len(self._stamps)
        if n == 0:
            return fallback
        if n == 1 or stamp_sec <= 0.0:
            return self._joints[-1]
        stamps = self._stamps
        if stamp_sec >= stamps[-1]:
            if (stamp_sec - stamps[-1]) <= max_extrap_sec:
                return self._joints[-1]
            return fallback
        if stamp_sec < stamps[0]:
            return self._joints[0]
        # Fast O(1) tail scan for recent detection timestamps before falling back to bisect.
        idx = n - 1
        tail_floor = max(0, n - 8)
        while idx > tail_floor and stamps[idx - 1] > stamp_sec:
            idx -= 1
        if idx == tail_floor and stamps[idx] > stamp_sec:
            idx = bisect_right(stamps, stamp_sec)
        t0, t1 = stamps[idx - 1], stamps[idx]
        dt = t1 - t0
        if dt <= 1e-6:
            return self._joints[idx]
        alpha = (stamp_sec - t0) / dt
        q0 = self._joints[idx - 1]
        q1 = self._joints[idx]
        return (
            q0[0] + alpha * (q1[0] - q0[0]),
            q0[1] + alpha * (q1[1] - q0[1]),
            q0[2] + alpha * (q1[2] - q0[2]),
            q0[3] + alpha * (q1[3] - q0[3]),
        )

    def is_stationary(
        self, window_sec: float = 0.08, max_delta_rad: float = 0.015
    ) -> bool:
        """Check whether the arm has settled within max_delta_rad over window_sec."""
        if len(self._stamps) < 2:
            return True
        latest_t = self._stamps[-1]
        latest_q = self._joints[-1]
        for idx in range(len(self._stamps) - 2, -1, -1):
            if latest_t - self._stamps[idx] >= window_sec:
                q_prev = self._joints[idx]
                return (
                    max(abs(latest_q[i] - q_prev[i]) for i in range(4))
                    <= max_delta_rad
                )
        return True


class TargetPoseEstimator:
    """Robust Huber-IRLS multi-frame 3D target estimator with outlier gating."""

    def __init__(
        self,
        window_size: int = 12,
        huber_delta_m: float = 0.002,
        outlier_gate_m: float = 0.045,
    ) -> None:
        """Configure sliding window size and robust M-estimator thresholds."""
        self.window_size = max(1, int(window_size))
        self.huber_delta_m = float(huber_delta_m)
        self.outlier_gate_m = float(outlier_gate_m)
        self._samples: Dict[str, Deque[Tuple[float, float, float, float]]] = {}

    def clear(self, label: Optional[str] = None) -> None:
        """Clear accumulated samples for one label or all labels."""
        if label is None:
            self._samples.clear()
        else:
            self._samples.pop(label.strip().lower(), None)

    def add_observation(
        self,
        label: str,
        xyz: Tuple[float, float, float],
        weight: float = 1.0,
    ) -> Tuple[float, float, float]:
        """Add a weighted 3D observation and return the current robust estimate."""
        key = label.strip().lower()
        buf = self._samples.get(key)
        if buf is None:
            buf = deque(maxlen=self.window_size)
            self._samples[key] = buf
        w = max(1e-4, float(weight))
        # Reject sudden gross outliers (e.g. partial jaw occlusion jump) once warmed up.
        if len(buf) >= 3:
            cur = self.estimate(label)
            if cur is not None:
                jump = math.hypot(xyz[0] - cur[0], xyz[1] - cur[1])
                if jump > self.outlier_gate_m and w < 0.5:
                    return cur
        buf.append((float(xyz[0]), float(xyz[1]), float(xyz[2]), w))
        est = self.estimate(label)
        return est if est is not None else xyz

    def sample_count(self, label: str) -> int:
        """Return number of fused observations stored for label."""
        buf = self._samples.get(label.strip().lower())
        return len(buf) if buf is not None else 0

    def estimate(self, label: str) -> Optional[Tuple[float, float, float]]:
        """Compute Huber-IRLS robust weighted 3D centroid for label."""
        buf = self._samples.get(label.strip().lower())
        if not buf:
            return None
        if len(buf) == 1:
            x, y, z, _ = buf[0]
            return (x, y, z)

        xs = [s[0] for s in buf]
        ys = [s[1] for s in buf]
        zs = [s[2] for s in buf]
        ws = [s[3] for s in buf]

        # Initialize at coordinate-wise median for 50% breakdown robustness.
        n = len(xs)
        mx = sorted(xs)[n // 2]
        my = sorted(ys)[n // 2]
        mz = sorted(zs)[n // 2]

        delta = self.huber_delta_m
        for _ in range(5):
            num_x = 0.0
            num_y = 0.0
            num_z = 0.0
            den = 0.0
            for x, y, z, w in zip(xs, ys, zs, ws):
                r = math.hypot(x - mx, y - my)
                hw = w if r <= delta else w * (delta / r)
                num_x += hw * x
                num_y += hw * y
                num_z += hw * z
                den += hw
            if den <= 1e-12:
                break
            mx = num_x / den
            my = num_y / den
            mz = num_z / den
        return (mx, my, mz)


def select_grasp_candidate(
    detections: Sequence[DetectionItem],
    target_classes: Sequence[str],
    min_confidence: float = 0.35,
    max_width_ratio: float = 0.65,
    image_width: int = 640,
    preferred_label: str = '',
    exclude_labels: Optional[Set[str]] = None,
    require_preferred: bool = False,
) -> Optional[DetectionItem]:
    """
    Select highest-confidence unpicked detection within size and class limits.

    When require_preferred=True (used during visual alignment), only detections
    matching preferred_label are eligible so the arm never jumps to another object
    if the locked target is momentarily occluded.
    """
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
        if require_preferred and pref_key:
            continue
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
    min_r: float = 0.15,
    max_r: float = 0.36,
    joints: Optional[Tuple[float, float, float, float]] = None,
    geom: ArmGeometry = ArmGeometry(),
    clamp_to_workspace: bool = False,
    intrinsics: Optional[CameraIntrinsics] = None,
    mount: Optional[EyeInHandMount] = None,
) -> Optional[Tuple[float, float, float]]:
    """Project a camera pixel onto z=plane_z using live eye-in-hand FK or static pose."""
    if cam.eye_in_hand and joints is not None:
        intr = intrinsics if intrinsics is not None else cam.to_intrinsics()
        mnt = mount if mount is not None else cam.to_mount()
        pt = pixel_to_base_3d(u, v, joints, plane_z, intr, geom, mnt)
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


def project_detection_with_weight(
    det: DetectionItem,
    cam: CameraConfig,
    plane_z: float,
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry = ArmGeometry(),
    intrinsics: Optional[CameraIntrinsics] = None,
    mount: Optional[EyeInHandMount] = None,
    min_r: float = 0.15,
    max_r: float = 0.36,
) -> Optional[Tuple[Tuple[float, float, float], float, bool]]:
    """Project a detection and return (xyz, quality_weight, is_clean)."""
    intr = intrinsics if intrinsics is not None else cam.to_intrinsics()
    mnt = mount if mount is not None else cam.to_mount()
    xyz = pixel_to_arm_base_3d(
        det.cx,
        det.cy,
        cam,
        plane_z,
        min_r=min_r,
        max_r=max_r,
        joints=joints,
        geom=geom,
        clamp_to_workspace=False,
        intrinsics=intr,
        mount=mnt,
    )
    if xyz is None:
        return None
    p_cam, _ = eye_in_hand_camera_pose(joints, geom, mnt)
    cam_h = max(0.05, p_cam[2] - plane_z)
    clean = is_detection_clean(
        det.cx, det.cy, det.width, det.height, cam.width, cam.height
    )
    weight = detection_quality_weight(
        det.cx, det.cy, det.width, det.height, det.score, cam_h, cam.width, cam.height
    )
    return (xyz, weight, clean)


def build_grasp_plan(
    target_xyz: Tuple[float, float, float],
    cfg: GraspConfig,
    geom: ArmGeometry = ArmGeometry(),
    ref_joints: Optional[Sequence[float]] = None,
    mount: Optional[EyeInHandMount] = None,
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
        ref_joints=ref_joints,
    )
    if q_pre is None:
        return None
    q_grasp = solve_ik_4dof(
        tx,
        ty,
        tz,
        cfg.tip_pitch_rad,
        geom,
        pitch_search_deg=cfg.pitch_search_deg,
        ref_joints=q_pre,
    )
    if q_grasp is None:
        return None
    q_lift = solve_ik_4dof(
        lift_xyz[0],
        lift_xyz[1],
        lift_xyz[2],
        cfg.tip_pitch_rad,
        geom,
        pitch_search_deg=cfg.pitch_search_deg,
        ref_joints=q_grasp,
    )
    if q_lift is None:
        return None

    # Optional camera-centered inspection hover pose for occlusion-free visual align.
    inspect_xyz: Optional[Tuple[float, float, float]] = None
    inspect_joints: Optional[Tuple[float, float, float, float]] = None
    if mount is not None:
        cand_inspect = compute_camera_centered_hover_xyz(
            target_xyz,
            hover_height_m=cfg.inspect_height_m,
            tip_pitch_rad=cfg.tip_pitch_rad,
            mount=mount,
        )
        q_insp = solve_ik_4dof(
            cand_inspect[0],
            cand_inspect[1],
            cand_inspect[2],
            cfg.tip_pitch_rad,
            geom,
            pitch_search_deg=cfg.pitch_search_deg,
            ref_joints=ref_joints or q_pre,
        )
        if q_insp is not None:
            inspect_xyz = cand_inspect
            inspect_joints = q_insp

    return GraspPlan(
        target_xyz=target_xyz,
        pre_grasp_xyz=pre_xyz,
        lift_xyz=lift_xyz,
        pre_grasp_joints=q_pre,
        grasp_joints=q_grasp,
        lift_joints=q_lift,
        drop_joints=cfg.drop_joints,
        stow_joints=cfg.stow_joints,
        inspect_xyz=inspect_xyz,
        inspect_joints=inspect_joints,
    )
