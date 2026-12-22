#!/usr/bin/env python3
"""ROS 2 collector for benchmark_autonomy.py (odom->map pose, plan, CTE, scan, TF)."""
from __future__ import annotations

import math
import time

import bench_metrics as bm

def check_scan_not_p13(scan_ranges: list[float]) -> bool:
    finite = [r for r in scan_ranges if math.isfinite(r)]
    if not finite:
        return False
    if all(0.092 <= r <= 0.130 for r in finite):
        return False
    return True


_RCLPY_INITED = False


def _ensure_rclpy() -> object:
    global _RCLPY_INITED
    import rclpy
    if not _RCLPY_INITED and not rclpy.ok():
        rclpy.init()
        _RCLPY_INITED = True
    return rclpy


class Collector:
    """rclpy subscriptions for pose/path/cmd_vel/scan, imported lazily."""

    def __init__(self) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        self.rclpy = _ensure_rclpy()
        self.node = rclpy.create_node("meister_autonomy_bench")
        self.poses: list[bm.PoseSample] = []
        self.plan: list[bm.Point] = []
        self.last_plan: list[bm.Point] = []
        self.cte: list[float] = []
        self.replan_count = 0
        self.steer: list[float] = []
        self.scan_ok = False
        self.min_obstacle = float("inf")
        self.collisions = 0
        self.t0 = time.monotonic()
        self.map_to_odom: tuple[float, float, float] | None = None
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.node.create_subscription(Path, "/plan", self._on_plan, 5)
        self.node.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.node.create_subscription(TFMessage, "/tf", self._on_tf, 20)

    def _on_tf(self, msg) -> None:
        for tf in msg.transforms:
            if tf.header.frame_id.lstrip("/") != "map" or tf.child_frame_id.lstrip("/") != "odom":
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.map_to_odom = (t.x, t.y, yaw)

    def _on_odom(self, msg) -> None:
        if self.map_to_odom is None:
            return
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ox, oy = msg.pose.pose.position.x, msg.pose.pose.position.y
        tx, ty, tyaw = self.map_to_odom
        cx, sx = math.cos(tyaw), math.sin(tyaw)
        mx, my = tx + cx * ox - sx * oy, ty + sx * ox + cx * oy
        myaw = bm.angle_diff(yaw + tyaw, 0.0)
        self.poses.append(bm.PoseSample(time.monotonic() - self.t0, mx, my, myaw))
        if self.plan:
            self.cte.append(bm.point_to_polyline_distance(mx, my, self.plan))

    def _on_plan(self, msg) -> None:
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(pts) >= 2:
            if self.last_plan and (len(pts) != len(self.last_plan) or any(
                    math.hypot(a[0] - b[0], a[1] - b[1]) > 1e-3
                    for a, b in zip(pts, self.last_plan))):
                self.replan_count += 1
            self.plan = pts
            self.last_plan = pts

    def _on_cmd(self, msg) -> None:
        self.steer.append(math.atan2(msg.angular.z * 0.6075, max(abs(msg.linear.x), 0.05)))

    def _on_scan(self, msg) -> None:
        ranges = list(msg.ranges)
        if _check_scan_not_p13(ranges):
            self.scan_ok = True
        finite = [r for r in ranges if math.isfinite(r)]
        if finite:
            self.min_obstacle = min(self.min_obstacle, min(finite))
            if min(finite) < 0.08:
                self.collisions += 1

    def spin_once(self) -> None:
        self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def close(self) -> None:
        # rclpy node teardown can deadlock with CycloneDDS in this container environment;
        # the node is intentionally left for OS process cleanup (main exits via os._exit).
        self.node = None


