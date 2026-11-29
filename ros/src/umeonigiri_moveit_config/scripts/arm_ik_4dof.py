#!/usr/bin/env python3
"""4自由度アーム (J1:Yaw, J2..J4:Pitch) の解析的逆運動学 (Closed-Form IK) ソルバ。

KDL 数値反復と異なり、~1 us で 100% 決定論的に解を求め、
手先ピッチ角（例: 真下向き pi rad）を維持しつつ肘上 (elbow-up) 解を優先する。
実機 URDF 確定時は ArmGeometry のリンク長・可動域だけ差し替えればそのまま使える。
"""
from dataclasses import dataclass
import math
from typing import List, Optional, Tuple


@dataclass(frozen=True)
class ArmGeometry:
    z0: float = 0.13   # base_link -> J2(shoulder pitch) 高さ [m] (0.05 + 0.08)
    l1: float = 0.20   # 上腕長 [m] (J2 -> J3)
    l2: float = 0.18   # 前腕長 [m] (J3 -> J4)
    l3: float = 0.05   # 手首 -> TCP 長 [m]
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
    """(j1, j2, j3, j4) [rad] -> (x, y, z, tip_pitch_rad)。
    URDF 規約: 角度 0 で +Z 上向き、+Y 軸回転で +X 方向へ傾く。
    tip_pitch_rad = j2 + j3 + j4（pi が真下 -Z 向き）。
    """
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
    """目標 TCP 座標 (x, y, z) と手先ピッチ角 tip_pitch_rad に対する厳密解析解を返す。

    pitch_search_deg > 0 の場合、厳密ピッチで可動域外なら指定角度幅内で最も近いピッチを自動探索する。
    """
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

        # 通常向き (r >= 0) と背面折り返し (r <= 0, j1 +/- pi) の両方を評価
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

                # 肘の高さ z_elbow をスコア化し、床障害物を避けやすい肘上 (elbow-up) を優先
                z_elbow = geom.z0 + geom.l1 * math.cos(j2)
                score = z_elbow if prefer_elbow_up else -z_elbow
                # 通常向き (r_sign > 0) を僅かに優先して不要な 180 度旋回を防ぐ
                if r_sign < 0.0:
                    score -= 0.05
                candidates.append((score, (j1_cand, j2, j3, j4)))

        if candidates:
            candidates.sort(key=lambda item: item[0], reverse=True)
            return candidates[0][1]

    return None


if __name__ == "__main__":
    sol = solve_ik_4dof(0.22, 0.05, 0.12, tip_pitch_rad=math.pi, pitch_search_deg=30.0)
    print("solution:", sol)
    if sol is not None:
        print("fk:", forward_kinematics_4dof(sol))
