#!/usr/bin/env python3
"""ROS 2 collector for benchmark_autonomy.py (odom->map pose, plan, CTE, scan, TF)."""
from __future__ import annotations

import math
import threading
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
    """rclpy subscriptions for pose/path/cmd_vel/scan/clock/map, imported lazily."""

    def __init__(self) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        self.rclpy = _ensure_rclpy()
        self.node = rclpy.create_node("meister_autonomy_bench")
        self._lock = threading.Lock()
        self._spin_stop = threading.Event()
        self._spin_thread: threading.Thread | None = None
        self._executor = None
        self.poses: list[bm.PoseSample] = []
        self.plan: list[bm.Point] = []
        self.last_plan: list[bm.Point] = []
        self.cte: list[float] = []
        self.replan_count = 0
        self.replan_jump_count = 0
        self.steer: list[tuple[float, float, float]] = []
        self.scan_ok = False
        self.min_obstacle = float("inf")
        self.collisions = 0
        self.clock_first_s: float | None = None
        self.clock_last_s: float | None = None
        self.clock_mission_start_s: float | None = None
        self.known_area_ratio: float | None = None
        self.t0 = time.monotonic()
        self.map_to_odom: tuple[float, float, float] | None = None
        clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.node.create_subscription(Path, "/plan", self._on_plan, 5)
        self.node.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.node.create_subscription(TFMessage, "/tf", self._on_tf, 20)
        self.node.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
        self.node.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)

    @property
    def sim_time_s(self) -> float:
        with self._lock:
            start = (self.clock_mission_start_s
                     if self.clock_mission_start_s is not None else self.clock_first_s)
            if start is None or self.clock_last_s is None:
                return 0.0
            return max(0.0, self.clock_last_s - start)

    def mark_mission_start(self) -> None:
        with self._lock:
            self.clock_mission_start_s = self.clock_last_s
            self.poses.clear()
            self.plan = []
            self.last_plan = []
            self.cte.clear()
            self.steer.clear()
            self.replan_count = 0
            self.replan_jump_count = 0
            self.collisions = 0
            self.min_obstacle = float("inf")

    def is_scan_ok(self) -> bool:
        with self._lock:
            return self.scan_ok

    def get_known_area_ratio(self) -> float | None:
        with self._lock:
            return self.known_area_ratio

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            start = (self.clock_mission_start_s
                     if self.clock_mission_start_s is not None else self.clock_first_s)
            sim_time = (max(0.0, self.clock_last_s - start)
                        if (start is not None and self.clock_last_s is not None) else 0.0)
            return {
                "poses": list(self.poses),
                "cte": list(self.cte),
                "steer": list(self.steer),
                "collisions": self.collisions,
                "replan_count": self.replan_count,
                "replan_jump_count": self.replan_jump_count,
                "min_obstacle": self.min_obstacle,
                "known_area_ratio": self.known_area_ratio,
                "sim_time_s": sim_time,
            }

    def _on_clock(self, msg) -> None:
        t_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        with self._lock:
            if self.clock_first_s is None:
                self.clock_first_s = t_s
            self.clock_last_s = t_s

    def _on_map(self, msg) -> None:
        data = msg.data
        if not data:
            return
        known = sum(1 for c in data if c >= 0)
        ratio = known / len(data)
        with self._lock:
            self.known_area_ratio = ratio

    def _on_tf(self, msg) -> None:
        for tf in msg.transforms:
            if tf.header.frame_id.lstrip("/") != "map" or tf.child_frame_id.lstrip("/") != "odom":
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self._lock:
                self.map_to_odom = (t.x, t.y, yaw)

    def _on_odom(self, msg) -> None:
        with self._lock:
            m2o = self.map_to_odom
            plan = self.plan
            clock_last = self.clock_last_s
        if m2o is None:
            return
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ox, oy = msg.pose.pose.position.x, msg.pose.pose.position.y
        tx, ty, tyaw = m2o
        cx, sx = math.cos(tyaw), math.sin(tyaw)
        mx, my = tx + cx * ox - sx * oy, ty + sx * ox + cx * oy
        myaw = bm.angle_diff(yaw + tyaw, 0.0)
        t_s = clock_last if clock_last is not None else (time.monotonic() - self.t0)
        cte_val = bm.point_to_polyline_distance(mx, my, plan) if plan else None
        with self._lock:
            self.poses.append(bm.PoseSample(t_s, mx, my, myaw))
            if cte_val is not None:
                self.cte.append(cte_val)

    def _on_plan(self, msg) -> None:
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(pts) >= 2:
            with self._lock:
                if self.last_plan and (len(pts) != len(self.last_plan) or any(
                        math.hypot(a[0] - b[0], a[1] - b[1]) > 1e-3
                        for a, b in zip(pts, self.last_plan))):
                    self.replan_count += 1
                    same_goal = math.hypot(
                        pts[-1][0] - self.last_plan[-1][0],
                        pts[-1][1] - self.last_plan[-1][1]) < 0.05
                    if same_goal and self.poses:
                        cur = self.poses[-1]
                        d_old = bm.point_to_polyline_distance(cur.x, cur.y, self.last_plan)
                        d_new = bm.point_to_polyline_distance(cur.x, cur.y, pts)
                        if abs(d_new - d_old) > 0.05:
                            self.replan_jump_count += 1
                self.plan = pts
                self.last_plan = pts

    def _on_cmd(self, msg) -> None:
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)
        # 4WS symmetric steer angle uses half wheelbase (L/2 = 0.30375 m).
        steer_rad = math.atan2(wz * 0.30375, max(abs(vx), 0.05))
        with self._lock:
            t_s = (self.clock_last_s if self.clock_last_s is not None
                   else (time.monotonic() - self.t0))
            self.steer.append((t_s, steer_rad, vx))

    def _on_scan(self, msg) -> None:
        ranges = list(msg.ranges)
        is_ok = check_scan_not_p13(ranges)
        finite = [r for r in ranges if math.isfinite(r)]
        min_r = min(finite) if finite else None
        with self._lock:
            if is_ok:
                self.scan_ok = True
            if min_r is not None:
                self.min_obstacle = min(self.min_obstacle, min_r)
                if min_r < 0.08:
                    self.collisions += 1

    def start_spinning(self) -> None:
        if self._spin_thread is not None and self._spin_thread.is_alive():
            return
        if self.node is None:
            return
        from rclpy.executors import SingleThreadedExecutor
        self._spin_stop.clear()
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        self._executor = executor

        def _spin_loop() -> None:
            while not self._spin_stop.is_set() and self.node is not None and self.rclpy.ok():
                try:
                    executor.spin_once(timeout_sec=0.05)
                except Exception:
                    if self._spin_stop.is_set():
                        break
                    time.sleep(0.05)

        self._spin_thread = threading.Thread(
            target=_spin_loop, daemon=True, name="bench_collector_spin")
        self._spin_thread.start()

    def stop_spinning(self) -> None:
        self._spin_stop.set()
        thread = self._spin_thread
        if thread is not None:
            thread.join(timeout=2.0)
            if thread.is_alive():
                return
            self._spin_thread = None
        executor = self._executor
        self._executor = None
        if executor is not None:
            if self.node is not None:
                try:
                    executor.remove_node(self.node)
                except Exception:
                    pass
            try:
                executor.shutdown()
            except Exception:
                pass

    def spin_once(self) -> None:
        if self._spin_thread is not None and self._spin_thread.is_alive():
            time.sleep(0.05)
            return
        if self.node is not None:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def close(self) -> None:
        self.stop_spinning()
        # rclpy node teardown can deadlock with CycloneDDS in this container environment;
        # the node is intentionally left for OS process cleanup (main exits via os._exit).
        self.node = None


