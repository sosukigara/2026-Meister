#!/usr/bin/env python3
"""Render CAD-verified multi-view and kinematic verification images of the 2026-Meister Gazebo URDF.

Outputs to docs/images/:
  - urdf_overview_4views.png
  - urdf_arm_kinematics_check.png
  - urdf_rocker_bogie_kinematics.png
"""
from __future__ import annotations

import math
import struct
import time
from collections.abc import Callable, Sequence
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
MESH_DIR = REPO_ROOT / "ros" / "src" / "umeonigiri_description" / "meshes"
OUT_DIR = REPO_ROOT / "docs" / "images"

_stl_cache: dict[str, np.ndarray] = {}


def load_stl(filename: str) -> np.ndarray:
    if filename not in _stl_cache:
        path = MESH_DIR / filename
        with open(path, "rb") as f:
            header = f.read(84)
            if len(header) < 84:
                raise ValueError(f"STL header truncated ({len(header)} bytes): {path}")
            count = struct.unpack("<I", header[80:84])[0]
            expected_bytes = count * 50
            file_size = path.stat().st_size
            if file_size < 84 or file_size - 84 < expected_bytes:
                raise ValueError(
                    f"STL payload truncated ({max(0, file_size - 84)} != {expected_bytes} bytes): {path}"
                )
            payload = f.read(expected_bytes)
            if len(payload) != expected_bytes:
                raise ValueError(
                    f"STL payload truncated ({len(payload)} != {expected_bytes} bytes): {path}"
                )
            data = np.frombuffer(
                payload,
                dtype=[("normal", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")],
            )
            _stl_cache[filename] = data["v"].astype(np.float32).copy()
    return _stl_cache[filename]


def make_box(sx: float, sy: float, sz: float) -> np.ndarray:
    hx, hy, hz = sx / 2, sy / 2, sz / 2
    v = np.array(
        [
            [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
            [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
        ],
        dtype=np.float32,
    )
    idx = [
        (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
        (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
    ]
    return np.array([[v[a], v[b], v[c]] for a, b, c in idx], dtype=np.float32)


def make_cylinder(r: float, h: float, segs: int = 24) -> np.ndarray:
    ang = np.linspace(0, 2 * np.pi, segs, endpoint=False)
    tris = []
    hz = h / 2.0
    for i in range(segs):
        a0, a1 = ang[i], ang[(i + 1) % segs]
        x0, y0 = r * np.cos(a0), r * np.sin(a0)
        x1, y1 = r * np.cos(a1), r * np.sin(a1)
        tris.append([[x0, y0, -hz], [x1, y1, -hz], [x1, y1, hz]])
        tris.append([[x0, y0, -hz], [x1, y1, hz], [x0, y0, hz]])
        tris.append([[0, 0, hz], [x0, y0, hz], [x1, y1, hz]])
        tris.append([[0, 0, -hz], [x1, y1, -hz], [x0, y0, -hz]])
    return np.array(tris, dtype=np.float32)


def tf_matrix(
    xyz: Sequence[float] = (0.0, 0.0, 0.0),
    rpy: Sequence[float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = xyz
    return T


def rot_axis(axis: Sequence[float], angle: float) -> np.ndarray:
    ax = np.array(axis, dtype=np.float64)
    norm = float(np.linalg.norm(ax))
    if norm <= 1e-12:
        raise ValueError(f"rotation axis must be non-zero, got {axis!r}")
    ax /= norm
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = ax
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + s * K + (1 - c) * (K @ K)
    return T


def trans_axis(axis: Sequence[float], dist: float) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = np.array(axis, dtype=np.float64) * dist
    return T


def transform_tris(tris: np.ndarray, T: np.ndarray) -> np.ndarray:
    return tris @ T[:3, :3].astype(np.float32).T + T[:3, 3].astype(np.float32)


def build_robot_scene(
    arm_joints=(0.0, 0.0, 0.0, 0.0),
    gripper: float = 0.0,
    rocker_l: float = 0.0,
    rocker_r: float | None = None,
    bogie_l: float = 0.0,
    bogie_r: float = 0.0,
    steer_fl: float = 0.0,
    steer_fr: float = 0.0,
    steer_rl: float = 0.0,
    steer_rr: float = 0.0,
    with_arm: bool = True,
    with_chassis: bool = True,
):
    """Build exact articulated URDF transforms in base_footprint frame."""
    if rocker_r is None:
        rocker_r = -rocker_l  # mechanical differential bar coupling

    meshes: list[tuple[np.ndarray, tuple[float, float, float], str]] = []
    frames: dict[str, np.ndarray] = {}

    T_base = tf_matrix((0.0, 0.0, 0.3026))
    frames["base_footprint"] = np.eye(4)
    frames["base_link"] = T_base

    if with_chassis:
        meshes.append((transform_tris(load_stl("chassis_body.stl"), T_base), (0.68, 0.73, 0.79), "chassis_body"))
        w_stl = load_stl("wheel.stl")

        for side, y_sign, rk_ang, bg_ang, sf_ang, sr_ang, sshort in [
            ("left", 1.0, rocker_l, bogie_l, steer_fl, steer_rl, "l"),
            ("right", -1.0, rocker_r, bogie_r, steer_fr, steer_rr, "r"),
        ]:
            T_rk = T_base @ tf_matrix((0.0, y_sign * 0.1713, 0.0)) @ rot_axis((0, 1, 0), rk_ang)
            frames[f"rocker_{side}"] = T_rk
            meshes.append((transform_tris(load_stl(f"rocker_{side}.stl"), T_rk), (0.58, 0.65, 0.74), f"rocker_{side}"))

            T_sf = T_rk @ tf_matrix((0.3037, 0.0, -0.2126)) @ rot_axis((0, 0, 1), sf_ang)
            frames[f"wheel_f{sshort}"] = T_sf
            meshes.append((transform_tris(load_stl(f"steer_f{sshort}.stl"), T_sf), (0.52, 0.58, 0.68), f"steer_f{sshort}"))
            meshes.append((transform_tris(w_stl, T_sf), (0.15, 0.16, 0.19), f"wheel_f{sshort}"))

            T_bg = T_rk @ tf_matrix((-0.1520, 0.0, -0.0500)) @ rot_axis((0, 1, 0), bg_ang)
            frames[f"bogie_{side}"] = T_bg
            meshes.append((transform_tris(load_stl(f"bogie_{side}.stl"), T_bg), (0.48, 0.56, 0.66), f"bogie_{side}"))

            T_wm = T_bg @ tf_matrix((0.1516, 0.0, -0.1626))
            frames[f"wheel_m{sshort}"] = T_wm
            meshes.append((transform_tris(w_stl, T_wm), (0.15, 0.16, 0.19), f"wheel_m{sshort}"))

            T_sr = T_bg @ tf_matrix((-0.1517, 0.0, -0.1626)) @ rot_axis((0, 0, 1), sr_ang)
            frames[f"wheel_r{sshort}"] = T_sr
            meshes.append((transform_tris(load_stl(f"steer_r{sshort}.stl"), T_sr), (0.52, 0.58, 0.68), f"steer_r{sshort}"))
            meshes.append((transform_tris(w_stl, T_sr), (0.15, 0.16, 0.19), f"wheel_r{sshort}"))

        T_lidar = T_base @ tf_matrix((-0.0577, 0.0, 0.1147))
        frames["lidar_link"] = T_lidar
        meshes.append((transform_tris(load_stl("ld19_cad.stl"), T_lidar), (0.14, 0.16, 0.22), "lidar"))

        T_cam = T_base @ tf_matrix((0.096, 0.0, -0.035))
        frames["camera_link"] = T_cam
        meshes.append((transform_tris(make_box(0.018, 0.056, 0.022), T_cam @ tf_matrix((-0.016, 0, 0))), (0.68, 0.72, 0.78), "cam_bracket"))
        meshes.append((transform_tris(make_box(0.030, 0.095, 0.030), T_cam), (0.16, 0.18, 0.22), "cam_body"))
        meshes.append((transform_tris(make_box(0.004, 0.088, 0.024), T_cam @ tf_matrix((0.015, 0, 0))), (0.68, 0.72, 0.78), "cam_trim"))

    if with_arm:
        j1, j2, j3, j4 = arm_joints
        T_arm_base = T_base @ tf_matrix((0.0419, 0.0, -0.0545))
        frames["virtual_arm_base_link"] = T_arm_base
        meshes.append((transform_tris(load_stl("arm_base.stl"), T_arm_base), (0.22, 0.25, 0.30), "arm_base"))

        T_j1 = T_arm_base @ tf_matrix((0, 0, 0.0469)) @ rot_axis((0, 0, 1), j1)
        frames["virtual_joint1"] = T_j1
        meshes.append((transform_tris(load_stl("arm_shoulder.stl"), T_j1), (0.76, 0.79, 0.85), "arm_shoulder"))

        T_j2 = T_j1 @ tf_matrix((0, 0, 0.0841)) @ rot_axis((0, 1, 0), j2)
        frames["virtual_joint2"] = T_j2
        meshes.append((transform_tris(load_stl("arm_upper.stl"), T_j2), (0.20, 0.23, 0.28), "arm_upper"))

        T_j3 = T_j2 @ tf_matrix((0, 0, 0.2860)) @ rot_axis((0, 1, 0), j3)
        frames["virtual_joint3"] = T_j3
        meshes.append((transform_tris(load_stl("arm_forearm.stl"), T_j3), (0.24, 0.28, 0.34), "arm_forearm"))

        T_j4 = T_j3 @ tf_matrix((0, 0, 0.2805)) @ rot_axis((0, 1, 0), j4)
        frames["virtual_joint4"] = T_j4
        meshes.append((transform_tris(load_stl("arm_wrist.stl"), T_j4), (0.18, 0.21, 0.26), "arm_wrist"))

        T_pinch = T_j4 @ tf_matrix((0, 0, 0.1172))
        frames["pinch_center"] = T_pinch

        T_fl = T_j4 @ tf_matrix((0, 0.011, 0.1172)) @ trans_axis((0, 1, 0), gripper)
        frames["finger_left"] = T_fl
        meshes.append((transform_tris(load_stl("arm_finger_left.stl"), T_fl @ tf_matrix((0, -0.011, 0))), (0.12, 0.48, 0.95), "finger_left"))

        T_fr = T_j4 @ tf_matrix((0, -0.011, 0.1172)) @ trans_axis((0, -1, 0), gripper)
        frames["finger_right"] = T_fr
        meshes.append((transform_tris(load_stl("arm_finger_right.stl"), T_fr @ tf_matrix((0, 0.011, 0))), (0.95, 0.42, 0.12), "finger_right"))

        T_acam = T_j4 @ tf_matrix((-0.062, 0.0, 0.030), (0, -math.pi / 2, 0))
        frames["arm_camera"] = T_acam
        meshes.append((transform_tris(make_box(0.024, 0.044, 0.024), T_acam), (0.15, 0.17, 0.20), "acam_body"))
        meshes.append((transform_tris(make_cylinder(0.009, 0.012), T_acam @ tf_matrix((0.016, 0, 0), (0, math.pi / 2, 0))), (0.05, 0.80, 0.92), "acam_lens"))

    return meshes, frames


def render_scene(
    meshes: Sequence[tuple[np.ndarray, tuple[float, float, float], str]],
    cam_pos: Sequence[float] | np.ndarray,
    target: Sequence[float] | np.ndarray,
    up: Sequence[float] = (0, 0, 1),
    width: int = 900,
    height: int = 700,
    ortho: bool = True,
    ortho_scale: float = 1.32,
    fov_deg: float = 35.0,
    bg_color: tuple[float, float, float] = (0.96, 0.97, 0.985),
    draw_ground: bool = True,
    ground_z: float = -0.001,
    cull_backfaces: bool = True,
) -> tuple[np.ndarray, Callable[[Sequence[float] | np.ndarray], tuple[float, float]]]:
    if width <= 0 or height <= 0:
        raise ValueError(f"invalid render dimensions: {width}x{height}")
    cam_pos_arr = np.array(cam_pos, dtype=np.float64)
    target_arr = np.array(target, dtype=np.float64)
    up_arr = np.array(up, dtype=np.float64)

    fwd = target_arr - cam_pos_arr
    fwd_norm = float(np.linalg.norm(fwd))
    if fwd_norm <= 1e-12:
        raise ValueError("cam_pos and target must not coincide")
    fwd /= fwd_norm
    right = np.cross(fwd, up_arr)
    if np.linalg.norm(right) < 1e-6:
        right = np.cross(fwd, np.array([0.0, 1.0, 0.0]))
    if np.linalg.norm(right) < 1e-6:
        right = np.cross(fwd, np.array([1.0, 0.0, 0.0]))
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)

    R_cam = np.vstack([right, cam_up, fwd]).astype(np.float32)
    t_cam = -R_cam @ cam_pos_arr.astype(np.float32)

    aspect = width / float(height)

    def project_pt(pt: Sequence[float] | np.ndarray) -> tuple[float, float]:
        p = R_cam @ np.array(pt, dtype=np.float32) + t_cam
        if ortho:
            half_h = ortho_scale / 2.0
            half_w = half_h * aspect
            return float((p[0] / half_w * 0.5 + 0.5) * width), float((0.5 - p[1] / half_h * 0.5) * height)
        f = 1.0 / math.tan(math.radians(fov_deg) / 2.0)
        pz = max(float(p[2]), 1e-4)
        return float((p[0] / pz * (f / aspect) * 0.5 + 0.5) * width), float((0.5 - p[1] / pz * f * 0.5) * height)

    all_tris: list[np.ndarray] = []
    all_cols: list[np.ndarray] = []
    if draw_ground:
        s = 0.65
        all_tris.append(np.array([[[-s, -s, ground_z], [s, -s, ground_z], [s, s, ground_z]], [[-s, -s, ground_z], [s, s, ground_z], [-s, s, ground_z]]], dtype=np.float32))
        all_cols.append(np.array([(0.90, 0.92, 0.94)] * 2, dtype=np.float32))

    for tris_item, rgb, _ in meshes:
        if len(tris_item) == 0:
            continue
        all_tris.append(tris_item)
        all_cols.append(np.broadcast_to(np.array(rgb, dtype=np.float32), (len(tris_item), 3)))

    if not all_tris:
        fb_empty = np.empty((height, width, 3), dtype=np.float32)
        fb_empty[:, :] = bg_color
        return (np.clip(fb_empty, 0, 1) * 255).astype(np.uint8), project_pt

    tris = np.concatenate(all_tris, axis=0)
    base_cols = np.concatenate(all_cols, axis=0)

    e1 = tris[:, 1, :] - tris[:, 0, :]
    e2 = tris[:, 2, :] - tris[:, 0, :]
    normals = np.cross(e1, e2)
    nlen = np.linalg.norm(normals, axis=1, keepdims=True)
    valid = nlen[:, 0] > 1e-10
    if cull_backfaces:
        # Keep front-facing triangles (normal dot -fwd > 0), matching Gazebo/OGRE2 back-face culling
        valid &= ((normals @ (-fwd.astype(np.float32))) > 0.0)
    tris, base_cols, normals = tris[valid], base_cols[valid], normals[valid] / nlen[valid]

    L1 = (fwd * -0.55 + right * 0.45 + cam_up * 0.70).astype(np.float32)
    L1 /= np.linalg.norm(L1)
    L2 = (fwd * -0.40 - right * 0.65 + cam_up * 0.35).astype(np.float32)
    L2 /= np.linalg.norm(L2)
    shade = np.clip(0.28 + 0.56 * np.abs(normals @ L1) + 0.22 * np.abs(normals @ L2), 0.0, 1.05)[:, None]
    cols = np.clip(base_cols * shade, 0.0, 1.0)

    v_cam = tris @ R_cam.T + t_cam
    cx, cy, cz = v_cam[:, :, 0], v_cam[:, :, 1], v_cam[:, :, 2]

    if ortho:
        half_h = ortho_scale / 2.0
        half_w = half_h * aspect
        u = (cx / half_w * 0.5 + 0.5) * width
        v = (0.5 - cy / half_h * 0.5) * height
    else:
        f = 1.0 / math.tan(math.radians(fov_deg) / 2.0)
        cz_safe = np.maximum(cz, 0.05)
        u = (cx / cz_safe * (f / aspect) * 0.5 + 0.5) * width
        v = (0.5 - cy / cz_safe * f * 0.5) * height
    z = cz

    u0, u1, u2 = u[:, 0], u[:, 1], u[:, 2]
    v0, v1, v2 = v[:, 0], v[:, 1], v[:, 2]
    z0, z1, z2 = z[:, 0], z[:, 1], z[:, 2]

    area = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0)
    keep = (np.abs(area) > 1e-4) & (np.min(z, axis=1) > 0.05)

    umin = np.maximum(0, np.floor(np.minimum(np.minimum(u0, u1), u2)).astype(np.int32))
    umax = np.minimum(width - 1, np.ceil(np.maximum(np.maximum(u0, u1), u2)).astype(np.int32))
    vmin = np.maximum(0, np.floor(np.minimum(np.minimum(v0, v1), v2)).astype(np.int32))
    vmax = np.minimum(height - 1, np.ceil(np.maximum(np.maximum(v0, v1), v2)).astype(np.int32))
    keep &= (umin <= umax) & (vmin <= vmax)
    idx_all = np.nonzero(keep)[0]

    fb = np.empty((height, width, 3), dtype=np.float32)
    fb[:, :] = bg_color
    zbuf = np.full((height, width), np.inf, dtype=np.float32)

    bw = umax[idx_all] - umin[idx_all] + 1
    bh = vmax[idx_all] - vmin[idx_all] + 1
    small_mask = (bw <= 6) & (bh <= 6)
    small_idx = idx_all[small_mask]
    large_idx = idx_all[~small_mask]

    if len(small_idx) > 0:
        du = np.arange(6, dtype=np.int32)
        dv = np.arange(6, dtype=np.int32)
        DU, DV = np.meshgrid(du, dv)
        DU, DV = DU.ravel()[None, :], DV.ravel()[None, :]
        for start in range(0, len(small_idx), 15000):
            b = small_idx[start : start + 15000]
            px = umin[b, None] + DU
            py = vmin[b, None] + DV
            in_box = (px <= umax[b, None]) & (py <= vmax[b, None])
            pxf, pyf = px.astype(np.float32) + 0.5, py.astype(np.float32) + 0.5
            a0, b0 = u0[b, None], v0[b, None]
            a1, b1 = u1[b, None], v1[b, None]
            a2, b2 = u2[b, None], v2[b, None]
            inv_a = (1.0 / area[b])[:, None]
            w0 = ((a1 - pxf) * (b2 - pyf) - (a2 - pxf) * (b1 - pyf)) * inv_a
            w1 = ((a2 - pxf) * (b0 - pyf) - (a0 - pxf) * (b2 - pyf)) * inv_a
            w2 = 1.0 - w0 - w1
            inside = in_box & (w0 >= -5e-3) & (w1 >= -5e-3) & (w2 >= -5e-3)
            bi, pi = np.nonzero(inside)
            if len(bi) == 0:
                continue
            gx, gy = px[bi, pi], py[bi, pi]
            gz = w0[bi, pi] * z0[b[bi]] + w1[bi, pi] * z1[b[bi]] + w2[bi, pi] * z2[b[bi]]
            gc = cols[b[bi]]
            order = np.argsort(-gz)
            gx, gy, gz, gc = gx[order], gy[order], gz[order], gc[order]
            better = gz < zbuf[gy, gx]
            if np.any(better):
                zbuf[gy[better], gx[better]] = gz[better]
                fb[gy[better], gx[better]] = gc[better]

    for i in large_idx:
        xs = np.arange(umin[i], umax[i] + 1, dtype=np.float32) + 0.5
        ys = np.arange(vmin[i], vmax[i] + 1, dtype=np.float32) + 0.5
        PX, PY = np.meshgrid(xs, ys)
        inv_a = 1.0 / area[i]
        w0 = ((u1[i] - PX) * (v2[i] - PY) - (u2[i] - PX) * (v1[i] - PY)) * inv_a
        w1 = ((u2[i] - PX) * (v0[i] - PY) - (u0[i] - PX) * (v2[i] - PY)) * inv_a
        w2 = 1.0 - w0 - w1
        tol = -1.5e-2 if min(umax[i]-umin[i], vmax[i]-vmin[i]) <= 2 else -2e-3
        mask = (w0 >= tol) & (w1 >= tol) & (w2 >= tol)
        if not np.any(mask):
            continue
        gz = w0[mask] * z0[i] + w1[mask] * z1[i] + w2[mask] * z2[i]
        sub_z = zbuf[vmin[i] : vmax[i] + 1, umin[i] : umax[i] + 1]
        sub_fb = fb[vmin[i] : vmax[i] + 1, umin[i] : umax[i] + 1]
        upd = np.zeros_like(mask)
        upd[mask] = gz < sub_z[mask]
        if np.any(upd):
            sub_z[upd] = w0[upd] * z0[i] + w1[upd] * z1[i] + w2[upd] * z2[i]
            sub_fb[upd] = cols[i]

    return (np.clip(fb, 0, 1) * 255).astype(np.uint8), project_pt


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    # === 1. 4-View Overview ===
    meshes_home, frames_home = build_robot_scene(arm_joints=(0, 0, 0, 0), gripper=0.0, with_arm=True)
    fig, axes = plt.subplots(2, 2, figsize=(15, 11.5), dpi=140, facecolor="#F7F9FC")
    fig.suptitle("2026-Meister Gazebo URDF (Articulated 6W 4WS Rocker-Bogie + 4-DOF Arm) — 4-View CAD Verification", fontsize=14, fontweight="bold", color="#1A2433", y=0.98)

    img_iso, proj_iso = render_scene(meshes_home, cam_pos=(1.35, -1.15, 0.95), target=(0.0, 0.0, 0.48), ortho_scale=1.32)
    ax = axes[0, 0]
    ax.imshow(img_iso)
    ax.set_title("Isometric 3/4 View (Front-Right, +X Forward)", fontsize=11, fontweight="bold", pad=6)
    o = proj_iso((0, 0, 0))
    for vec, col, lbl in [((0.25, 0, 0), "#E53935", "+X (Fwd)"), ((0, 0.25, 0), "#43A047", "+Y (Left)"), ((0, 0, 0.25), "#1E88E5", "+Z (Up)")]:
        p = proj_iso(vec)
        ax.annotate("", xy=p, xytext=o, arrowprops=dict(arrowstyle="->", color=col, lw=2))
        ax.text(p[0] + 5, p[1], lbl, color=col, fontsize=8, fontweight="bold")
    ax.axis("off")

    img_side, proj_side = render_scene(meshes_home, cam_pos=(0.0, -2.0, 0.48), target=(0.0, 0.0, 0.48), ortho_scale=1.32)
    ax = axes[0, 1]
    ax.imshow(img_side)
    ax.set_title("Side Profile (+X Right) — Wheelbase, Heights & Mounted Camera", fontsize=11, fontweight="bold", pad=6)
    gL, gR = proj_side((-0.55, 0, 0)), proj_side((0.55, 0, 0))
    ax.plot([gL[0], gR[0]], [gL[1], gR[1]], "--", color="#546E7A", lw=1.2, alpha=0.8)
    p_rl, p_ml, p_fl = proj_side((-0.3037, 0, 0.09)), proj_side((-0.0004, 0, 0.09)), proj_side((0.3037, 0, 0.09))
    for p in (p_rl, p_ml, p_fl):
        ax.plot(p[0], p[1], "o", color="#FF5722", ms=5)
    ax.annotate("", xy=(p_fl[0], p_fl[1] + 62), xytext=(p_rl[0], p_rl[1] + 62), arrowprops=dict(arrowstyle="<->", color="#D84315", lw=1.6))
    ax.text((p_fl[0] + p_rl[0]) / 2, p_fl[1] + 78, "Wheelbase = 607.5 mm (CAD: 607.5 mm)", ha="center", color="#BF360C", fontsize=8.5, fontweight="bold")
    p_bl, p_lid, p_arm = proj_side((0.0, 0, 0.3026)), proj_side((-0.0577, 0, 0.4173)), proj_side((0.0419, 0, 0.2481))
    ax.annotate("base_link (rocker shaft)\nz = 302.6 mm", xy=p_bl, xytext=(p_bl[0] - 220, p_bl[1] - 65),
                arrowprops=dict(arrowstyle="->", color="#1565C0", lw=1.2), fontsize=8, color="#0D47A1", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#90CAF9", alpha=0.9))
    ax.annotate("LD19 LiDAR\nz = 417.3 mm", xy=p_lid, xytext=(p_lid[0] - 210, p_lid[1] - 55),
                arrowprops=dict(arrowstyle="->", color="#6A1B9A", lw=1.2), fontsize=8, color="#4A148C", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#CE93D8", alpha=0.9))
    ax.annotate("Arm Base\n(41.9, 0, 248.1 mm)", xy=p_arm, xytext=(p_arm[0] + 95, p_arm[1] - 25),
                arrowprops=dict(arrowstyle="->", color="#2E7D32", lw=1.2), fontsize=8, color="#1B5E20", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#A5D6A7", alpha=0.9))
    ax.axis("off")

    img_front, proj_front = render_scene(meshes_home, cam_pos=(2.0, 0.0, 0.48), target=(0.0, 0.0, 0.48), ortho_scale=1.32)
    ax = axes[1, 0]
    ax.imshow(img_front)
    ax.set_title("Front View (Looking -X) — Track Width & Symmetry", fontsize=11, fontweight="bold", pad=6)
    p_wl, p_wr = proj_front((0.3037, 0.1713, 0.09)), proj_front((0.3037, -0.1713, 0.09))
    ax.plot([p_wl[0], p_wr[0]], [p_wl[1], p_wr[1]], "o", color="#FF5722", ms=5)
    ax.annotate("", xy=(p_wl[0], p_wl[1] + 62), xytext=(p_wr[0], p_wr[1] + 62), arrowprops=dict(arrowstyle="<->", color="#D84315", lw=1.6))
    ax.text((p_wl[0] + p_wr[0]) / 2, p_wl[1] + 78, "Track Width = 342.5 mm (y = ±171.3 mm)", ha="center", color="#BF360C", fontsize=8.5, fontweight="bold")
    ax.axis("off")

    img_top, proj_top = render_scene(meshes_home, cam_pos=(0.0, 0.0, 2.2), target=(0.0, 0.0, 0.25), up=(0, 1, 0), ortho_scale=1.05, draw_ground=False)
    ax = axes[1, 1]
    ax.imshow(img_top)
    ax.set_title("Top Plan View (+X Right, +Y Up) — 6W 4WS Layout & Bin", fontsize=11, fontweight="bold", pad=6)
    bp = [proj_top(c) for c in [(-0.2112, -0.107, 0.42), (-0.0912, -0.107, 0.42), (-0.0912, 0.107, 0.42), (-0.2112, 0.107, 0.42), (-0.2112, -0.107, 0.42)]]
    ax.plot([p[0] for p in bp], [p[1] for p in bp], "-", color="#00897B", lw=2)
    ax.text(bp[0][0] - 10, bp[2][1] - 12, "Rear Bin P0058", color="#00695C", fontsize=8.5, fontweight="bold")
    for wn, wx, wy, st in [("FL (4WS)", 0.3037, 0.1713, True), ("FR (4WS)", 0.3037, -0.1713, True), ("ML (Fix)", -0.0004, 0.1713, False), ("MR (Fix)", -0.0004, -0.1713, False), ("RL (4WS)", -0.3037, 0.1713, True), ("RR (4WS)", -0.3037, -0.1713, True)]:
        p = proj_top((wx, wy, 0.09))
        ax.text(p[0], p[1] + (-28 if wy > 0 else 32), wn, ha="center", fontsize=8, fontweight="bold", color="#1565C0" if st else "#455A64")
    ax.axis("off")

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plt.savefig(OUT_DIR / "urdf_overview_4views.png", dpi=140)
    plt.close(fig)

    # === 2. 4-DOF Arm Kinematics & Fixed Symmetric Gripper ===
    fig, axes = plt.subplots(2, 2, figsize=(15, 11.5), dpi=140, facecolor="#F7F9FC")
    fig.suptitle("4-DOF Arm (virtual_arm.urdf.xacro) — Cleaned Meshes, Reach & Symmetric Gripper", fontsize=14, fontweight="bold", color="#1A2433", y=0.98)

    ax = axes[0, 0]
    img_a0, proj_a0 = render_scene(meshes_home, cam_pos=(0.05, -2.0, 0.58), target=(0.05, 0.0, 0.58), ortho_scale=1.18)
    ax.imshow(img_a0)
    ax.set_title("A. Home Pose [0, 0, 0, 0] — Cleaned arm_upper & arm_wrist", fontsize=11, fontweight="bold", pad=6)
    jpts = [
        ("Base", frames_home["virtual_arm_base_link"][:3, 3], (65, 10)),
        ("J1 (Yaw, +46.9mm)", frames_home["virtual_joint1"][:3, 3], (70, 5)),
        ("J2 (Shldr, +84.1mm)", frames_home["virtual_joint2"][:3, 3], (75, -5)),
        ("J3 (Elbow, l1=286.0mm)", frames_home["virtual_joint3"][:3, 3], (75, 0)),
        ("J4 (Wrist, l2=280.5mm)", frames_home["virtual_joint4"][:3, 3], (75, 0)),
        ("Pinch TCP (l3=117.2mm)", frames_home["pinch_center"][:3, 3], (75, -5)),
    ]
    prev_p = None
    for lbl, pt3, off in jpts:
        p = proj_a0(pt3)
        if prev_p is not None:
            ax.plot([prev_p[0], p[0]], [prev_p[1], p[1]], "-", color="#FF6F00", lw=2.2)
        ax.plot(p[0], p[1], "o", color="#FF6F00", mec="white", mew=1.2, ms=6)
        ax.annotate(lbl, xy=p, xytext=(p[0] + off[0], p[1] + off[1]), arrowprops=dict(arrowstyle="->", color="#E65100", lw=1.0),
                    fontsize=8, color="#BF360C", fontweight="bold", bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="#FFCC80", alpha=0.92))
        prev_p = p
    ax.axis("off")

    meshes_pg, frames_pg = build_robot_scene(arm_joints=(0.0, 0.9845, 0.2775, 1.8796), gripper=0.04, with_arm=True)
    img_pg, proj_pg = render_scene(meshes_pg, cam_pos=(0.18, -2.0, 0.36), target=(0.18, 0.0, 0.36), ortho_scale=1.12)
    ax = axes[0, 1]
    ax.imshow(img_pg)
    tcp_pg = frames_pg["pinch_center"][:3, 3]
    ax.set_title(f"B. pre_grasp [0, 0.98, 0.28, 1.88] (TCP: x={tcp_pg[0]:.3f}, z={tcp_pg[2]:.3f} m)", fontsize=11, fontweight="bold", pad=6)
    p_tcp = proj_pg(tcp_pg)
    ax.plot(p_tcp[0], p_tcp[1], "o", color="#00C853", mec="white", ms=7)
    ax.axis("off")

    meshes_dr, frames_dr = build_robot_scene(arm_joints=(0.0, 0.2899, -2.0616, -1.3699), gripper=0.04, with_arm=True)
    img_dr, proj_dr = render_scene(meshes_dr, cam_pos=(0.0, -2.0, 0.42), target=(0.0, 0.0, 0.42), ortho_scale=1.12)
    ax = axes[1, 0]
    ax.imshow(img_dr)
    tcp_dr = frames_dr["pinch_center"][:3, 3]
    ax.set_title(f"C. Rear-Bin Drop [0, 0.29, -2.06, -1.37] (TCP: x={tcp_dr[0]:.3f}, z={tcp_dr[2]:.3f} m)", fontsize=11, fontweight="bold", pad=6)
    bpts = [proj_dr(c) for c in [(-0.2112, 0, 0.3427), (-0.0912, 0, 0.3427), (-0.0912, 0, 0.4210), (-0.2112, 0, 0.4210), (-0.2112, 0, 0.3427)]]
    ax.plot([p[0] for p in bpts], [p[1] for p in bpts], "-", color="#00897B", lw=2.2)
    p_tdr = proj_dr(tcp_dr)
    ax.plot(p_tdr[0], p_tdr[1], "o", color="#00C853", mec="white", ms=7)
    ax.axis("off")

    meshes_gopen, frames_gopen = build_robot_scene(arm_joints=(0, 0, 0, 0), gripper=0.03, with_arm=True, with_chassis=False)
    w_center = frames_gopen["virtual_joint4"][:3, 3] + np.array([0.0, 0.0, 0.075])
    img_g, proj_g = render_scene(meshes_gopen, cam_pos=w_center + np.array([0.28, -0.22, 0.14]), target=w_center, ortho_scale=0.26, draw_ground=False)
    ax = axes[1, 1]
    ax.imshow(img_g)
    ax.set_title("D. Fixed Symmetric Gripper Close-Up (gripper = 0.03 m OPEN)", fontsize=11, fontweight="bold", pad=6)
    p_pc = proj_g(frames_gopen["pinch_center"][:3, 3])
    p_py = proj_g(frames_gopen["pinch_center"][:3, 3] + np.array([0, 0.05, 0]))
    p_my = proj_g(frames_gopen["pinch_center"][:3, 3] + np.array([0, -0.05, 0]))
    ax.annotate("", xy=p_py, xytext=p_pc, arrowprops=dict(arrowstyle="->", color="#1565C0", lw=2.2))
    ax.annotate("", xy=p_my, xytext=p_pc, arrowprops=dict(arrowstyle="->", color="#E65100", lw=2.2))
    ax.text(p_py[0] + 4, p_py[1], "+Y (Left)", color="#0D47A1", fontsize=8.5, fontweight="bold")
    ax.text(p_my[0] - 58, p_my[1], "-Y (Right)", color="#BF360C", fontsize=8.5, fontweight="bold")
    ax.axis("off")

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plt.savefig(OUT_DIR / "urdf_arm_kinematics_check.png", dpi=140)
    plt.close(fig)

    # === 3. Articulated Rocker-Bogie + 4WS Kinematics Demonstration ===
    fig, axes = plt.subplots(1, 2, figsize=(15, 6.4), dpi=140, facecolor="#F7F9FC")
    fig.suptitle("Articulated 6W 4WS Rocker-Bogie Kinematics Verification (chassis.xacro)", fontsize=14, fontweight="bold", color="#1A2433", y=0.98)

    ax = axes[0]
    ax.imshow(img_side)
    ax.set_title("A. Neutral Pose — All Active CAD Joints (Rocker / Bogie / 4WS / 6WD)", fontsize=11, fontweight="bold", pad=6)
    for lbl, pt3, off in [
        ("Rocker Pivot\n(revolute Y, diff mimic)", (0.0, 0.1713, 0.3026), (-230, -68)),
        ("Bogie Pivot\n(-152, ±171.3, 252.6mm)", (-0.1520, 0.1713, 0.2526), (-230, -25)),
        ("FL/FR 4WS Steer (Z)\n+ Drive (Y)", (0.3037, 0.1713, 0.09), (20, -65)),
        ("ML/MR Drive (Y)", (-0.0004, 0.1713, 0.09), (-30, 52)),
        ("RL/RR 4WS Steer (Z)\n+ Drive (Y)", (-0.3037, 0.1713, 0.09), (-95, 52)),
    ]:
        p = proj_side(pt3)
        ax.plot(p[0], p[1], "o", color="#2E7D32", mec="white", mew=1.4, ms=8)
        ax.annotate(lbl, xy=p, xytext=(p[0] + off[0], p[1] + off[1]), arrowprops=dict(arrowstyle="->", color="#1B5E20", lw=1.2),
                    fontsize=8, color="#1B5E20", fontweight="bold", bbox=dict(boxstyle="round,pad=0.18", fc="#E8F5E9", ec="#81C784", alpha=0.94))
    ax.axis("off")

    # Panel B: Articulated pose (Rocker L +12 deg, R -12 deg diff, Bogie L -15 deg, R +15 deg, 4WS +/-25 deg)
    meshes_art, _ = build_robot_scene(
        arm_joints=(0.0, -0.55, 1.15, 0.80),
        rocker_l=math.radians(12.0),
        rocker_r=math.radians(-12.0),
        bogie_l=math.radians(-15.0),
        bogie_r=math.radians(15.0),
        steer_fl=math.radians(25.0),
        steer_fr=math.radians(25.0),
        steer_rl=math.radians(-25.0),
        steer_rr=math.radians(-25.0),
        with_arm=True,
    )
    img_art, _ = render_scene(meshes_art, cam_pos=(1.35, -1.15, 0.90), target=(0.0, 0.0, 0.34), ortho_scale=1.18, ground_z=-0.085)
    ax = axes[1]
    ax.imshow(img_art)
    ax.set_title("B. Articulated Test: Rocker ±12° (Diff) + Bogie ∓15° + 4WS ±25°", fontsize=11, fontweight="bold", pad=6)
    ax.axis("off")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    plt.savefig(OUT_DIR / "urdf_rocker_bogie_kinematics.png", dpi=140)
    plt.close(fig)
    print(f"Rendered all 3 verification images to {OUT_DIR} in {time.time() - t0:.2f}s")


if __name__ == "__main__":
    main()
