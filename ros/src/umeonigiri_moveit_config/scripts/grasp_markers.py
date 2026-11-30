#!/usr/bin/env python3
"""Build RViz status markers for the eye-in-hand grasp state machine."""

import math
from typing import Optional, Tuple


def build_status_markers(
    *,
    frame_id: str,
    stamp,
    state: str,
    label: str,
    target_xyz: Optional[Tuple[float, float, float]],
    busy: bool,
    cfg,
    Marker,
    MarkerArray,
    Point,
):
    """Build workspace, state and target markers for one status tick."""
    markers = MarkerArray()

    for ring_id, radius, alpha in (
        (0, cfg.workspace_max_r, 0.7),
        (4, cfg.workspace_min_r, 0.4),
    ):
        ring = Marker()
        ring.header.frame_id = frame_id
        ring.header.stamp = stamp
        ring.ns = 'workspace'
        ring.id = ring_id
        ring.type = Marker.LINE_STRIP
        ring.action = Marker.ADD
        ring.scale.x = 0.004
        ring.color.r = 0.2
        ring.color.g = 0.7
        ring.color.b = 1.0
        ring.color.a = alpha
        for step in range(37):
            ang = (2.0 * math.pi * step) / 36.0
            pt = Point()
            pt.x = radius * math.cos(ang)
            pt.y = radius * math.sin(ang)
            pt.z = cfg.grasp_plane_z
            ring.points.append(pt)
        markers.markers.append(ring)

    text = Marker()
    text.header.frame_id = frame_id
    text.header.stamp = stamp
    text.ns = 'state'
    text.id = 1
    text.type = Marker.TEXT_VIEW_FACING
    text.action = Marker.ADD
    text.pose.position.z = 0.48
    text.scale.z = 0.045
    text.color.r = 1.0
    text.color.g = 1.0
    text.color.b = 1.0
    text.color.a = 1.0
    text.text = (
        f'{state} ({label})'
        if label
        else state
    )
    markers.markers.append(text)

    if target_xyz is not None:
        tx, ty, tz = target_xyz
        sphere = Marker()
        sphere.header.frame_id = frame_id
        sphere.header.stamp = stamp
        sphere.ns = 'target'
        sphere.id = 2
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = tx
        sphere.pose.position.y = ty
        sphere.pose.position.z = tz
        sphere.scale.x = 0.05
        sphere.scale.y = 0.05
        sphere.scale.z = 0.05
        sphere.color.r = 0.1 if busy else 1.0
        sphere.color.g = 0.9
        sphere.color.b = 0.2
        sphere.color.a = 0.9
        markers.markers.append(sphere)

        arrow = Marker()
        arrow.header.frame_id = frame_id
        arrow.header.stamp = stamp
        arrow.ns = 'target'
        arrow.id = 3
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        p_start = Point(x=tx, y=ty, z=tz + cfg.approach_height_m)
        p_end = Point(x=tx, y=ty, z=tz + 0.025)
        arrow.points = [p_start, p_end]
        arrow.scale.x = 0.012
        arrow.scale.y = 0.024
        arrow.color.r = 0.2
        arrow.color.g = 0.9
        arrow.color.b = 1.0
        arrow.color.a = 0.9
        markers.markers.append(arrow)

    return markers
