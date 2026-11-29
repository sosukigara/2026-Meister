#!/usr/bin/env python3
"""Closed-form analytical IK solver for a 4-DOF (Yaw + 3x Pitch) arm."""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple


@dataclass(frozen=True)
class ArmGeometry:
    """Link lengths and joint limits for the 4-DOF arm."""

    z0: float = 0.13   # base_link -> J2(shoulder pitch) height [m] (0.05 + 0.08)
    l1: float = 0.20   # upper arm length [m] (J2 -> J3)
    l2: float = 0.18   # forearm length [m] (J3 -> J4)
    l3: float = 0.05   # wrist -> TCP length [m]
    j1_limits: Tuple[float, float] = (-2.5, 2.5)
    j2_limits: Tuple[float, float] = (-1.5, 1.5)
    j3_limits: Tuple[float, float] = (-1.5, 1.5)
    j4_limits: Tuple[float, float] = (-1.5, 1.5)


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _in_limits(val: float, lim: Tuple[float, float], eps: float = 1e-6) -> bool:
    return (lim[0] - eps) <= val <= (lim[1] + eps)


def forward_kinematics_4dof(
    joints: Tuple[float, float, float, float],
    geom: ArmGeometry = ArmGeometry(),
) -> Tuple[float, float, float, float]:
    """Compute TCP pose (x, y, z, tip_pitch_rad) from 4 joint angles [rad]."""
    j1, j2, j3, j4 = joints
    a1 = j2
    a2 = j2 + j3
    a3 = j2 + j3 + j4
    r = geom.l1 * math.sin(a1) + geom.l2 * math.sin(a2) + geom.l3 * math.sin(a3)
    z = geom.z0 + geom.l1 * math.cos(a1) + geom.l2 * math.cos(a2) + geom.l3 * math.cos(a3)
    x = r * math.cos(j1)
    y = r * math.sin(j1)
    return (x, y, z, _wrap_pi(a3))


def solve_ik_4dof(
    x: float,
    y: float,
    z: float,
    tip_pitch_rad: float = math.pi,
    geom: ArmGeometry = ArmGeometry(),
    prefer_elbow_up: bool = True,
    pitch_search_deg: float = 0.0,
) -> Optional[Tuple[float, float, float, float]]:
    """Solve analytical 4-DOF IK for target TCP (x, y, z) and tip pitch."""
    pitch_offsets = [0.0]
    if pitch_search_deg > 0.0:
        step = 5.0
        deg = step
        while deg <= pitch_search_deg + 1e-6:
            pitch_offsets.append(math.radians(deg))
            pitch_offsets.append(-math.radians(deg))
            deg += step

    r_raw = math.hypot(x, y)
    j1_base = math.atan2(y, x) if r_raw > 1e-7 else 0.0

    for dp in pitch_offsets:
        phi = tip_pitch_rad + dp
        candidates: List[Tuple[float, Tuple[float, float, float, float]]] = []

        for j1_cand, r_sign in ((j1_base, 1.0), (_wrap_pi(j1_base + math.pi), -1.0)):
            if not _in_limits(j1_cand, geom.j1_limits):
                continue
            r = r_raw * r_sign
            rw = r - geom.l3 * math.sin(phi)
            zw = (z - geom.z0) - geom.l3 * math.cos(phi)

            d2 = rw * rw + zw * zw
            denom = 2.0 * geom.l1 * geom.l2
            if denom <= 0.0:
                continue
            cos_j3 = (d2 - geom.l1 * geom.l1 - geom.l2 * geom.l2) / denom
            if cos_j3 < -1.0 - 1e-6 or cos_j3 > 1.0 + 1e-6:
                continue
            cos_j3 = max(-1.0, min(1.0, cos_j3))
            acos_j3 = math.acos(cos_j3)

            for j3 in (acos_j3, -acos_j3):
                if not _in_limits(j3, geom.j3_limits):
                    continue
                k1 = geom.l1 + geom.l2 * math.cos(j3)
                k2 = geom.l2 * math.sin(j3)
                j2 = _wrap_pi(math.atan2(rw, zw) - math.atan2(k2, k1))
                if not _in_limits(j2, geom.j2_limits):
                    continue
                j4 = _wrap_pi(phi - j2 - j3)
                if not _in_limits(j4, geom.j4_limits):
                    continue

                z_elbow = geom.z0 + geom.l1 * math.cos(j2)
                score = z_elbow if prefer_elbow_up else -z_elbow
                if r_sign < 0.0:
                    score -= 0.05
                candidates.append((score, (j1_cand, j2, j3, j4)))

        if candidates:
            candidates.sort(key=lambda item: item[0], reverse=True)
            return candidates[0][1]

    return None


if __name__ == '__main__':
    # Reachable top-down demo target inside virtual_arm joint limits.
    demo_sol = solve_ik_4dof(
        0.22, 0.05, 0.25, tip_pitch_rad=math.pi, pitch_search_deg=35.0
    )
    print('solution:', demo_sol)
    if demo_sol is not None:
        print('fk:', forward_kinematics_4dof(demo_sol))
