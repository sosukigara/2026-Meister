#!/usr/bin/env python3
"""Closed-form analytical IK/FK/Jacobian solver for a 4-DOF (Yaw + 3x Pitch) arm."""

from dataclasses import dataclass, field
import math
from typing import Optional, Sequence, Tuple

import numpy as np

_TWO_PI = 2.0 * math.pi
_PI = math.pi


@dataclass(frozen=True)
class ArmGeometry:
    """Link lengths and joint limits matching virtual_arm.urdf.xacro."""

    z0: float = 0.13   # base_link -> J2 (shoulder pitch) height [m] (0.05 + 0.08)
    l1: float = 0.20   # upper arm length [m] (J2 -> J3)
    l2: float = 0.18   # forearm length [m] (J3 -> J4)
    l3: float = 0.09   # wrist -> gripper pinch center length [m]
    j1_limits: Tuple[float, float] = (-2.5, 2.5)
    j2_limits: Tuple[float, float] = (-1.57, 1.57)
    j3_limits: Tuple[float, float] = (-2.2, 2.2)
    j4_limits: Tuple[float, float] = (-2.0, 2.0)
    _l1_sq: float = field(init=False, repr=False, compare=False)
    _l2_sq: float = field(init=False, repr=False, compare=False)
    _inv_2l1l2: float = field(init=False, repr=False, compare=False)
    _min_d2: float = field(init=False, repr=False, compare=False)
    _max_d2: float = field(init=False, repr=False, compare=False)
    _j1_lo: float = field(init=False, repr=False, compare=False)
    _j1_hi: float = field(init=False, repr=False, compare=False)
    _j2_lo: float = field(init=False, repr=False, compare=False)
    _j2_hi: float = field(init=False, repr=False, compare=False)
    _j3_lo: float = field(init=False, repr=False, compare=False)
    _j3_hi: float = field(init=False, repr=False, compare=False)
    _j4_lo: float = field(init=False, repr=False, compare=False)
    _j4_hi: float = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        """Precompute squared link lengths and padded limits once."""
        object.__setattr__(self, '_l1_sq', self.l1 * self.l1)
        object.__setattr__(self, '_l2_sq', self.l2 * self.l2)
        object.__setattr__(self, '_inv_2l1l2', 0.5 / (self.l1 * self.l2))
        object.__setattr__(self, '_min_d2', (self.l1 - self.l2) ** 2 - 1e-7)
        object.__setattr__(self, '_max_d2', (self.l1 + self.l2) ** 2 + 1e-7)
        object.__setattr__(self, '_j1_lo', self.j1_limits[0] - 1e-6)
        object.__setattr__(self, '_j1_hi', self.j1_limits[1] + 1e-6)
        object.__setattr__(self, '_j2_lo', self.j2_limits[0] - 1e-6)
        object.__setattr__(self, '_j2_hi', self.j2_limits[1] + 1e-6)
        object.__setattr__(self, '_j3_lo', self.j3_limits[0] - 1e-6)
        object.__setattr__(self, '_j3_hi', self.j3_limits[1] + 1e-6)
        object.__setattr__(self, '_j4_lo', self.j4_limits[0] - 1e-6)
        object.__setattr__(self, '_j4_hi', self.j4_limits[1] + 1e-6)


def _wrap_pi(angle: float) -> float:
    """Wrap angle to (-pi, pi] without trig overhead."""
    a = (angle + _PI) % _TWO_PI - _PI
    return _PI if a == -_PI else a


def forward_kinematics_4dof(
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry = ArmGeometry(),
) -> Tuple[float, float, float, float]:
    """Compute TCP pose (x, y, z, tip_pitch_rad) from 4 joint angles [rad]."""
    j1, j2, j3, j4 = joints
    a1 = j2
    a2 = j2 + j3
    a3 = a2 + j4
    r = geom.l1 * math.sin(a1) + geom.l2 * math.sin(a2) + geom.l3 * math.sin(a3)
    z = geom.z0 + geom.l1 * math.cos(a1) + geom.l2 * math.cos(a2) + geom.l3 * math.cos(a3)
    return (r * math.cos(j1), r * math.sin(j1), z, _wrap_pi(a3))


def forward_kinematics_4dof_batch(
    joints_array: np.ndarray,
    geom: ArmGeometry = ArmGeometry(),
) -> np.ndarray:
    """Vectorized FK for an (N, 4) joint-angle array -> (N, 4) [x, y, z, pitch]."""
    q = np.asarray(joints_array, dtype=np.float64)
    if q.ndim == 1:
        q = q.reshape(1, 4)
    j1 = q[:, 0]
    a1 = q[:, 1]
    a2 = a1 + q[:, 2]
    a3 = a2 + q[:, 3]
    r = geom.l1 * np.sin(a1) + geom.l2 * np.sin(a2) + geom.l3 * np.sin(a3)
    z = geom.z0 + geom.l1 * np.cos(a1) + geom.l2 * np.cos(a2) + geom.l3 * np.cos(a3)
    x = r * np.cos(j1)
    y = r * np.sin(j1)
    pitch = (a3 + _PI) % _TWO_PI - _PI
    return np.column_stack((x, y, z, pitch))


def jacobian_4dof(
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry = ArmGeometry(),
) -> np.ndarray:
    """Compute analytical 3x4 positional Jacobian d(x,y,z)/d(j1..j4)."""
    j1, j2, j3, j4 = joints
    a1 = j2
    a2 = j2 + j3
    a3 = a2 + j4
    s1, c1 = math.sin(a1), math.cos(a1)
    s2, c2 = math.sin(a2), math.cos(a2)
    s3, c3 = math.sin(a3), math.cos(a3)
    cj1, sj1 = math.cos(j1), math.sin(j1)

    l1, l2, l3 = geom.l1, geom.l2, geom.l3
    r = l1 * s1 + l2 * s2 + l3 * s3

    dr_dj4 = l3 * c3
    dr_dj3 = l2 * c2 + dr_dj4
    dr_dj2 = l1 * c1 + dr_dj3

    dz_dj4 = -l3 * s3
    dz_dj3 = -l2 * s2 + dz_dj4
    dz_dj2 = -l1 * s1 + dz_dj3

    return np.array(
        [
            [-r * sj1, dr_dj2 * cj1, dr_dj3 * cj1, dr_dj4 * cj1],
            [r * cj1, dr_dj2 * sj1, dr_dj3 * sj1, dr_dj4 * sj1],
            [0.0, dz_dj2, dz_dj3, dz_dj4],
        ],
        dtype=np.float64,
    )


def _solve_single_pitch(
    r_raw: float,
    dz_base: float,
    j1_base: float,
    phi: float,
    geom: ArmGeometry,
    prefer_elbow_up: bool,
    ref_joints: Optional[Sequence[float]],
) -> Optional[Tuple[float, float, float, float]]:
    """Zero-allocation closed-form 4-DOF IK for a fixed tip pitch phi."""
    l1 = geom.l1
    l2 = geom.l2
    l3 = geom.l3
    l1_sq = geom._l1_sq
    l2_sq = geom._l2_sq
    inv_2l1l2 = geom._inv_2l1l2
    min_d2 = geom._min_d2
    max_d2 = geom._max_d2

    j1_lo, j1_hi = geom._j1_lo, geom._j1_hi
    j2_lo, j2_hi = geom._j2_lo, geom._j2_hi
    j3_lo, j3_hi = geom._j3_lo, geom._j3_hi
    j4_lo, j4_hi = geom._j4_lo, geom._j4_hi

    s_phi = math.sin(phi)
    c_phi = math.cos(phi)
    zw = dz_base - l3 * c_phi
    zw_sq = zw * zw
    l3_s_phi = l3 * s_phi

    best_score = -1e18
    best_q: Optional[Tuple[float, float, float, float]] = None
    j1_alt = _wrap_pi(j1_base + _PI)

    for j1_cand, r_sign in ((j1_base, 1.0), (j1_alt, -1.0)):
        if j1_cand < j1_lo or j1_cand > j1_hi:
            continue
        rw = r_raw * r_sign - l3_s_phi
        d2 = rw * rw + zw_sq
        if d2 < min_d2 or d2 > max_d2:
            continue
        cos_j3 = (d2 - l1_sq - l2_sq) * inv_2l1l2
        if cos_j3 < -1.0:
            cos_j3 = -1.0
        elif cos_j3 > 1.0:
            cos_j3 = 1.0
        acos_j3 = math.acos(cos_j3)
        base_ang = math.atan2(rw, zw)

        for j3 in (acos_j3, -acos_j3):
            if j3 < j3_lo or j3 > j3_hi:
                continue
            k1 = l1 + l2 * cos_j3
            k2 = l2 * math.sin(j3)
            j2 = _wrap_pi(base_ang - math.atan2(k2, k1))
            if j2 < j2_lo or j2 > j2_hi:
                continue
            j4 = _wrap_pi(phi - j2 - j3)
            if j4 < j4_lo or j4 > j4_hi:
                continue

            z_elbow = geom.z0 + l1 * math.cos(j2)
            score = z_elbow if prefer_elbow_up else -z_elbow
            if r_sign < 0.0:
                score -= 0.05
            if ref_joints is not None:
                dq2 = (
                    (j1_cand - ref_joints[0]) ** 2
                    + (j2 - ref_joints[1]) ** 2
                    + (j3 - ref_joints[2]) ** 2
                    + (j4 - ref_joints[3]) ** 2
                )
                score -= 0.15 * dq2
            if score > best_score:
                best_score = score
                best_q = (j1_cand, j2, j3, j4)

    return best_q


def solve_ik_4dof(
    x: float,
    y: float,
    z: float,
    tip_pitch_rad: float = _PI,
    geom: ArmGeometry = ArmGeometry(),
    prefer_elbow_up: bool = True,
    pitch_search_deg: float = 0.0,
    ref_joints: Optional[Sequence[float]] = None,
) -> Optional[Tuple[float, float, float, float]]:
    """Solve analytical 4-DOF IK for target TCP (x, y, z) and tip pitch."""
    r_raw = math.hypot(x, y)
    j1_base = math.atan2(y, x) if r_raw > 1e-7 else 0.0
    dz_base = z - geom.z0

    # Fast path: exact requested pitch (succeeds for almost all workspace targets).
    sol = _solve_single_pitch(
        r_raw, dz_base, j1_base, tip_pitch_rad, geom, prefer_elbow_up, ref_joints
    )
    if sol is not None or pitch_search_deg <= 0.0:
        return sol

    # Progressive fine-to-coarse pitch relaxation when exact pitch hits a limit.
    max_rad = math.radians(pitch_search_deg)
    step_rad = math.radians(2.5)
    dp = step_rad
    while dp <= max_rad + 1e-9:
        sol = _solve_single_pitch(
            r_raw, dz_base, j1_base, tip_pitch_rad + dp, geom, prefer_elbow_up, ref_joints
        )
        if sol is not None:
            return sol
        sol = _solve_single_pitch(
            r_raw, dz_base, j1_base, tip_pitch_rad - dp, geom, prefer_elbow_up, ref_joints
        )
        if sol is not None:
            return sol
        dp += step_rad
    return None


if __name__ == '__main__':
    demo_sol = solve_ik_4dof(
        0.26, 0.0, 0.045, tip_pitch_rad=_PI, pitch_search_deg=25.0
    )
    print('solution:', demo_sol)
    if demo_sol is not None:
        print('fk:', forward_kinematics_4dof(demo_sol))
