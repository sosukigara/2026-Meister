#!/usr/bin/env python3
"""Rich RViz MarkerArray, Path, and start/end RobotState builders for grasping."""

import math
from typing import Dict, List, Optional, Sequence, Tuple

from arm_ik_4dof import (
    ArmGeometry,
    forward_kinematics_4dof,
    forward_kinematics_4dof_batch,
)
from eye_in_hand_kinematics import (
    _camera_pose_flat,
    CameraIntrinsics,
    EyeInHandMount,
)
import numpy as np

_WORKSPACE_RING_CACHE: Dict[Tuple[float, float], list] = {}


def _get_ring_points(radius: float, plane_z: float):
    """Return cached 49-vertex Point list for a workspace annulus ring."""
    key = (round(float(radius), 5), round(float(plane_z), 5))
    pts = _WORKSPACE_RING_CACHE.get(key)
    if pts is None:
        from geometry_msgs.msg import Point

        pts = [
            Point(
                x=radius * math.cos((2.0 * math.pi * step) / 48.0),
                y=radius * math.sin((2.0 * math.pi * step) / 48.0),
                z=plane_z,
            )
            for step in range(49)
        ]
        _WORKSPACE_RING_CACHE[key] = pts
    return pts


def compute_camera_frustum_corners(
    joints: Tuple[float, float, float, float],
    plane_z: float,
    intrinsics: CameraIntrinsics,
    geom: ArmGeometry,
    mount: EyeInHandMount,
) -> Tuple[Tuple[float, float, float], List[Tuple[float, float, float]]]:
    """Compute eye-in-hand camera origin and 4 FOV corners in one FK pass."""
    px, py, pz, r00, r01, r02, r10, r11, r12, r20, r21, r22 = _camera_pose_flat(
        joints, geom, mount
    )
    cx, cy = intrinsics.cx, intrinsics.cy
    inv_fx, inv_fy = intrinsics.inv_fx, intrinsics.inv_fy
    w_f = float(intrinsics.width)
    h_f = float(intrinsics.height)
    dpz = plane_z - pz
    ground_corners: List[Tuple[float, float, float]] = []
    for u, v in ((0.0, 0.0), (w_f, 0.0), (w_f, h_f), (0.0, h_f)):
        ry = -(u - cx) * inv_fx
        rz = -(v - cy) * inv_fy
        dz = r20 + r21 * ry + r22 * rz
        if dz >= -1e-4:
            continue
        t = dpz / dz
        if t <= 0.0:
            continue
        dx = r00 + r01 * ry + r02 * rz
        dy = r10 + r11 * ry + r12 * rz
        ground_corners.append((px + t * dx, py + t * dy, plane_z))
    return (px, py, pz), ground_corners


def sample_joint_trajectory_tcp(
    joint_waypoints: Sequence[Tuple[float, float, float, float]],
    geom: ArmGeometry,
    steps_per_segment: int = 12,
) -> List[Tuple[float, float, float]]:
    """Interpolate joint waypoints into a smooth 3D TCP polyline using vectorized FK."""
    if not joint_waypoints:
        return []
    n_wp = len(joint_waypoints)
    if n_wp == 1:
        x, y, z, _ = forward_kinematics_4dof(joint_waypoints[0], geom)
        return [(x, y, z)]

    wps = np.asarray(joint_waypoints, dtype=np.float64)
    n_seg = n_wp - 1
    alphas = np.linspace(0.0, 1.0, steps_per_segment, endpoint=False)[:, None]
    q_all = np.empty((n_seg * steps_per_segment + 1, 4), dtype=np.float64)
    for seg in range(n_seg):
        q0 = wps[seg]
        dq = wps[seg + 1] - q0
        q_all[seg * steps_per_segment:(seg + 1) * steps_per_segment] = q0 + alphas * dq
    q_all[-1] = wps[-1]

    fk = forward_kinematics_4dof_batch(q_all, geom)
    return [(float(row[0]), float(row[1]), float(row[2])) for row in fk]


def build_display_robot_state(
    joint_names: Sequence[str],
    joints: Sequence[float],
    gripper_pos_m: float = 0.04,
    stamp=None,
    rgba: Tuple[float, float, float, float] = (0.15, 0.85, 0.45, 0.55),
    link_names: Sequence[str] = (
        'virtual_arm_base_link',
        'virtual_arm_shoulder_link',
        'virtual_arm_upper_link',
        'virtual_arm_forearm_link',
        'virtual_arm_wrist_link',
        'virtual_arm_tcp_link',
        'virtual_arm_right_finger_link',
        'virtual_arm_camera_link',
    ),
):
    """Build a moveit_msgs/DisplayRobotState for clean start/end URDF pose rendering."""
    from moveit_msgs.msg import DisplayRobotState, ObjectColor

    msg = DisplayRobotState()
    if stamp is not None:
        msg.state.joint_state.header.stamp = stamp
    msg.state.joint_state.name = list(joint_names) + [
        'virtual_gripper_joint',
        'virtual_gripper_right_joint',
    ]
    msg.state.joint_state.position = [float(v) for v in joints[:4]] + [
        float(gripper_pos_m),
        float(gripper_pos_m),
    ]
    r, g, b, a = rgba
    for link in link_names:
        oc = ObjectColor()
        oc.id = link
        oc.color.r = float(r)
        oc.color.g = float(g)
        oc.color.b = float(b)
        oc.color.a = float(a)
        msg.highlight_links.append(oc)
    return msg


def build_rviz_markers(
    base_frame: str,
    stamp,
    state: str,
    joints: Tuple[float, float, float, float],
    gripper_pos_m: float,
    geom: ArmGeometry,
    intrinsics: CameraIntrinsics,
    mount: EyeInHandMount,
    workspace_min_r: float,
    workspace_max_r: float,
    grasp_plane_z: float,
    approach_height_m: float,
    detected_3d: Sequence[Tuple[str, float, Tuple[float, float, float], bool]],
    active_target_xyz: Optional[Tuple[float, float, float]],
    active_label: str,
    planned_waypoints: Sequence[Tuple[str, Tuple[float, float, float]]],
    picked_models: Sequence[str],
    mission_total: int,
    last_align_err_mm: Optional[float],
    last_grasp_summary: str,
    busy: bool,
):
    """Build a comprehensive RViz MarkerArray (workspace, frustum, targets, plan, HUD)."""
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    markers = MarkerArray()

    def _pt(xyz: Tuple[float, float, float]) -> Point:
        return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))

    # Fixed IDs with per-marker DELETE avoid the flicker of a DELETEALL rebuild.

    # Workspace rings make the reachable annulus visible before a grasp is planned.
    for ring_id, radius, rgba in (
        (0, workspace_max_r, (0.15, 0.78, 1.0, 0.75)),
        (1, workspace_min_r, (0.15, 0.78, 1.0, 0.40)),
    ):
        m = Marker()
        m.header.frame_id = base_frame
        m.header.stamp = stamp
        m.ns = 'workspace'
        m.id = ring_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.004
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.points = _get_ring_points(radius, grasp_plane_z)
        markers.markers.append(m)

    # The basket outline marks where grasped objects are released.
    basket = Marker()
    basket.header.frame_id = base_frame
    basket.header.stamp = stamp
    basket.ns = 'workspace'
    basket.id = 2
    basket.type = Marker.CUBE
    basket.action = Marker.ADD
    basket.pose.position.x = 0.0
    basket.pose.position.y = 0.26
    basket.pose.position.z = 0.038
    basket.scale.x = 0.18
    basket.scale.y = 0.18
    basket.scale.z = 0.074
    basket.color.r, basket.color.g, basket.color.b, basket.color.a = (0.15, 0.50, 0.95, 0.22)
    markers.markers.append(basket)

    basket_lbl = Marker()
    basket_lbl.header.frame_id = base_frame
    basket_lbl.header.stamp = stamp
    basket_lbl.ns = 'workspace'
    basket_lbl.id = 3
    basket_lbl.type = Marker.TEXT_VIEW_FACING
    basket_lbl.action = Marker.ADD
    basket_lbl.pose.position.x = 0.0
    basket_lbl.pose.position.y = 0.26
    basket_lbl.pose.position.z = 0.10
    basket_lbl.scale.z = 0.028
    basket_lbl.color.r, basket_lbl.color.g, basket_lbl.color.b, basket_lbl.color.a = (
        0.55, 0.80, 1.0, 0.95
    )
    basket_lbl.text = f'DROP BASKET ({len(picked_models)}/{mission_total})'
    markers.markers.append(basket_lbl)

    # The frustum exposes eye-in-hand blind spots during visual alignment.
    p_cam, corners = compute_camera_frustum_corners(
        joints, grasp_plane_z, intrinsics, geom, mount
    )
    frustum = Marker()
    frustum.header.frame_id = base_frame
    frustum.header.stamp = stamp
    frustum.ns = 'camera_fov'
    frustum.id = 0
    frustum.type = Marker.LINE_LIST
    frustum.scale.x = 0.0025
    frustum.color.r, frustum.color.g, frustum.color.b, frustum.color.a = (
        0.98, 0.82, 0.18, 0.65
    )
    if len(corners) == 4:
        frustum.action = Marker.ADD
        for idx in range(4):
            frustum.points.append(_pt(p_cam))
            frustum.points.append(_pt(corners[idx]))
            frustum.points.append(_pt(corners[idx]))
            frustum.points.append(_pt(corners[(idx + 1) % 4]))
    else:
        frustum.action = Marker.DELETE
    markers.markers.append(frustum)

    ray = Marker()
    ray.header.frame_id = base_frame
    ray.header.stamp = stamp
    ray.ns = 'camera_fov'
    ray.id = 1
    ray.type = Marker.LINE_LIST
    ray.scale.x = 0.004
    ray.color.r, ray.color.g, ray.color.b, ray.color.a = (0.10, 0.95, 0.55, 0.90)
    if active_target_xyz is not None:
        ray.action = Marker.ADD
        ray.points.append(_pt(p_cam))
        ray.points.append(_pt(active_target_xyz))
    else:
        ray.action = Marker.DELETE
    markers.markers.append(ray)

    # A fixed slot count lets absent detections delete their stale markers.
    color_by_label: Dict[str, Tuple[float, float, float]] = {
        'grasp_red_can': (0.95, 0.22, 0.22),
        'grasp_green_bottle': (0.18, 0.88, 0.35),
        'grasp_orange_box': (0.98, 0.58, 0.10),
    }
    for slot in range(6):
        body = Marker()
        body.header.frame_id = base_frame
        body.header.stamp = stamp
        body.ns = 'detected_objects'
        body.id = slot * 2

        lbl = Marker()
        lbl.header.frame_id = base_frame
        lbl.header.stamp = stamp
        lbl.ns = 'detected_objects'
        lbl.id = slot * 2 + 1

        if slot < len(detected_3d):
            name, score, xyz, in_ws = detected_3d[slot]
            is_active = name == active_label and busy
            r, g, b = color_by_label.get(name, (0.85, 0.85, 0.25))
            body.action = Marker.ADD
            is_box = 'box' in name
            body.type = Marker.CUBE if is_box else Marker.CYLINDER
            body.pose.position.x, body.pose.position.y, body.pose.position.z = xyz
            body.scale.x = 0.046 if is_box else 0.050
            body.scale.y = 0.046 if is_box else 0.050
            body.scale.z = 0.064 if is_box else 0.090
            body.color.r, body.color.g, body.color.b = r, g, b
            body.color.a = 0.92 if is_active else (0.65 if in_ws else 0.25)

            lbl.action = Marker.ADD
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.pose.position.x = xyz[0]
            lbl.pose.position.y = xyz[1]
            lbl.pose.position.z = xyz[2] + 0.075
            lbl.scale.z = 0.022
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = (1.0, 1.0, 1.0, 0.95)
            tag = ' [LOCKED]' if is_active else ('' if in_ws else ' [OUT]')
            lbl.text = (
                f'{name} {int(score * 100)}%{tag}\n'
                f'({xyz[0]*1000:.0f}, {xyz[1]*1000:.0f}) mm'
            )
        else:
            body.action = Marker.DELETE
            lbl.action = Marker.DELETE
        markers.markers.append(body)
        markers.markers.append(lbl)

    # Planned waypoints make the IK solution inspectable before the arm moves.
    arrow = Marker()
    arrow.header.frame_id = base_frame
    arrow.header.stamp = stamp
    arrow.ns = 'plan_waypoints'
    arrow.id = 0
    arrow.type = Marker.ARROW
    if active_target_xyz is not None:
        tx, ty, tz = active_target_xyz
        arrow.action = Marker.ADD
        arrow.points = [
            Point(x=tx, y=ty, z=tz + approach_height_m),
            Point(x=tx, y=ty, z=tz + 0.025),
        ]
        arrow.scale.x = 0.010
        arrow.scale.y = 0.022
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (0.15, 0.95, 1.0, 0.9)
    else:
        arrow.action = Marker.DELETE
    markers.markers.append(arrow)

    wp_colors = (
        (0.20, 0.85, 1.0),  # PRE
        (0.15, 0.95, 0.35),  # GRASP
        (1.00, 0.80, 0.15),  # LIFT
        (0.80, 0.45, 1.00),  # DROP
    )
    for idx in range(4):
        dot = Marker()
        dot.header.frame_id = base_frame
        dot.header.stamp = stamp
        dot.ns = 'plan_waypoints'
        dot.id = 10 + idx * 2
        txt = Marker()
        txt.header.frame_id = base_frame
        txt.header.stamp = stamp
        txt.ns = 'plan_waypoints'
        txt.id = 11 + idx * 2
        if idx < len(planned_waypoints):
            wp_name, wp_xyz = planned_waypoints[idx]
            cr, cg, cb = wp_colors[idx % len(wp_colors)]
            dot.action = Marker.ADD
            dot.type = Marker.SPHERE
            dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = wp_xyz
            dot.scale.x = dot.scale.y = dot.scale.z = 0.022
            dot.color.r, dot.color.g, dot.color.b, dot.color.a = cr, cg, cb, 0.95

            txt.action = Marker.ADD
            txt.type = Marker.TEXT_VIEW_FACING
            txt.pose.position.x = wp_xyz[0]
            txt.pose.position.y = wp_xyz[1]
            txt.pose.position.z = wp_xyz[2] + 0.032
            txt.scale.z = 0.020
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = cr, cg, cb, 0.95
            txt.text = wp_name
        else:
            dot.action = Marker.DELETE
            txt.action = Marker.DELETE
        markers.markers.append(dot)
        markers.markers.append(txt)

    # The in-scene HUD keeps mission state readable without a second GUI.
    tcp_x, tcp_y, tcp_z, tcp_pitch = forward_kinematics_4dof(joints, geom)
    j_deg = [math.degrees(v) for v in joints]
    jaw_mm = gripper_pos_m * 2000.0 + 10.0
    align_str = f'{last_align_err_mm:.1f} mm' if last_align_err_mm is not None else '--'
    picked_str = ', '.join(picked_models) if picked_models else 'none'

    hud = Marker()
    hud.header.frame_id = base_frame
    hud.header.stamp = stamp
    hud.ns = 'telemetry_hud'
    hud.id = 0
    hud.type = Marker.TEXT_VIEW_FACING
    hud.action = Marker.ADD
    hud.pose.position.x = -0.08
    hud.pose.position.y = -0.18
    hud.pose.position.z = 0.48
    hud.scale.z = 0.026
    hud.color.r, hud.color.g, hud.color.b, hud.color.a = (0.94, 0.97, 1.0, 1.0)
    hud.text = (
        f'STATE: {state}   |   MISSION: {len(picked_models)}/{mission_total}\n'
        f'TARGET: {active_label or "--"}\n'
        f'TCP: ({tcp_x*1000:+.0f}, {tcp_y*1000:+.0f}, {tcp_z*1000:+.0f}) mm  '
        f'pitch={math.degrees(tcp_pitch):.0f} deg\n'
        f'JOINTS: J1={j_deg[0]:+.1f}  J2={j_deg[1]:+.1f}  '
        f'J3={j_deg[2]:+.1f}  J4={j_deg[3]:+.1f} deg\n'
        f'GRIPPER: {jaw_mm:.0f} mm  |  ALIGN ERR: {align_str}\n'
        f'GRASP CHECK: {last_grasp_summary}\n'
        f'PICKED: {picked_str}'
    )
    markers.markers.append(hud)
    return markers
