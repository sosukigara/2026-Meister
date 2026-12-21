#!/usr/bin/env python3
"""Headless autonomy regression benchmark (S1-S4).

Launches Gazebo headless with software GL, collects /odom, /plan, /cmd_vel and /scan
while driving goals through the Web UI API, then evaluates bench_metrics thresholds.
Use --self-test to validate the metrics pipeline without Gazebo/ROS.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import time
import urllib.request
from dataclasses import asdict

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_metrics as bm  # noqa: E402

ROOT = HERE.parents[3]

SCENARIOS = {
    "S1_maze_precision": {
        "world": "maze",
        "timeout_s": 180.0,
        "goals": [(-0.65, 2.60, 0.0), (-0.60, 0.90, 0.0), (0.50, -2.90, 0.0)],
    },
    "S2_warehouse_long": {
        "world": "warehouse",
        "timeout_s": 240.0,
        "goals": [(3.0, 0.0, 0.0), (3.0, 3.0, 1.57), (0.0, 3.0, 3.14)],
    },
    "S3_dynamic_obstacle": {
        "world": "dynamic_obstacle",
        "timeout_s": 180.0,
        "goals": [(4.0, 0.0, 0.0), (8.0, 0.0, 0.0)],
    },
    "S4_unknown_explore": {
        "world": "maze",
        "timeout_s": 300.0,
        "goals": [],
        "mapping": True,
    },
}


def _git_commit() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                                       text=True).strip()
    except Exception:
        return "unknown"


def _post(base: str, path: str, payload: dict) -> dict:
    data = json.dumps(payload).encode()
    req = urllib.request.Request(base + path, data=data,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        return json.load(resp)


def _get(base: str, path: str) -> dict:
    with urllib.request.urlopen(base + path, timeout=5) as resp:
        return json.load(resp)


def _proc_cpu_seconds(pid: int) -> float:
    try:
        parts = pathlib.Path(f"/proc/{pid}/stat").read_text().split()
        return (int(parts[13]) + int(parts[14])) / os.sysconf("SC_CLK_TCK")
    except Exception:
        return 0.0


def _check_scan_not_p13(scan_ranges: list[float]) -> bool:
    finite = [r for r in scan_ranges if math.isfinite(r)]
    if not finite:
        return False
    if all(0.092 <= r <= 0.130 for r in finite):
        return False
    return True


class Collector:
    """rclpy subscriptions for pose/path/cmd_vel/scan, imported lazily."""

    def __init__(self) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import LaserScan
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("meister_autonomy_bench")
        self.poses: list[bm.PoseSample] = []
        self.plan: list[bm.Point] = []
        self.steer: list[float] = []
        self.scan_ok = False
        self.min_obstacle = float("inf")
        self.collisions = 0
        self.t0 = time.monotonic()
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.node.create_subscription(Path, "/plan", self._on_plan, 5)
        self.node.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, 10)

    def _on_odom(self, msg) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.poses.append(bm.PoseSample(time.monotonic() - self.t0,
                                        msg.pose.pose.position.x,
                                        msg.pose.pose.position.y, yaw))

    def _on_plan(self, msg) -> None:
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(pts) >= 2:
            self.plan = pts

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
        self.node.destroy_node()
        self.rclpy.shutdown()


def _wait_api(timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            _get("http://127.0.0.1:8088", "/api/status")
            return True
        except Exception:
            time.sleep(0.5)
    return False


def _drive_goal(gx: float, gy: float, gyaw: float, timeout_s: float,
                collector: Collector) -> str:
    _post("http://127.0.0.1:8088", "/api/nav",
          {"waypoints": [{"x": gx, "y": gy, "yaw": gyaw}]})
    deadline = time.monotonic() + timeout_s
    state = "unknown"
    while time.monotonic() < deadline:
        collector.spin_once()
        try:
            state = _get("http://127.0.0.1:8088", "/api/status").get("state", "unknown")
        except Exception:
            state = "unknown"
        if state not in ("sending", "navigating", "starting"):
            break
    _post("http://127.0.0.1:8088", "/api/cancel", {})
    return state


def run_scenario(name: str, args: argparse.Namespace) -> bm.ScenarioResult:
    spec = SCENARIOS[name]
    world_arg = spec["world"]
    env = os.environ.copy()
    env.update({
        "LIBGL_ALWAYS_SOFTWARE": "1",
        "GALLIUM_DRIVER": "llvmpipe",
        "MEISTER_GL": "software",
        "ROS_DOMAIN_ID": env.get("ROS_DOMAIN_ID", "5"),
        "MEISTER_SENSOR_PROFILE": "lite",
    })
    cmd = [str(ROOT / "launch"), "--sim", world_arg]
    if args.no_launch:
        proc = None
    else:
        proc = subprocess.Popen(cmd, cwd=str(ROOT), env=env,
                                start_new_session=True, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
    collector = None
    try:
        collector = Collector()
        if not _wait_api(min(60.0, spec["timeout_s"])):
            raise RuntimeError("Web UI API :8088 did not become ready")
        # P13 guard: wait for a valid scan before sending motion.
        scan_deadline = time.monotonic() + 30.0
        while time.monotonic() < scan_deadline and not collector.scan_ok:
            collector.spin_once()
        if not collector.scan_ok and not args.allow_no_scan:
            raise RuntimeError("P13: /scan unavailable or all ranges frozen at 0.092-0.130 m")

        t_start = time.monotonic()
        for gx, gy, gyaw in spec["goals"]:
            _drive_goal(gx, gy, gyaw, spec["timeout_s"], collector)
        if spec.get("mapping"):
            # Exploration is driven by the existing coverage planner; allow it to run unattended.
            deadline = time.monotonic() + spec["timeout_s"]
            while time.monotonic() < deadline:
                collector.spin_once()
                try:
                    st = _get("http://127.0.0.1:8088", "/api/status")
                except Exception:
                    st = {}
                if st.get("state") in ("succeeded", "idle"):
                    break
                time.sleep(0.5)
        mission_time = time.monotonic() - t_start

        cte = bm.compute_cte(collector.poses, collector.plan)
        metrics: dict[str, float] = {
            "cte_p95_m": bm.percentile(cte, 0.95),
            "cte_max_m": max(cte) if cte else 0.0,
            "collision_count": float(collector.collisions),
            "mission_time_s": mission_time,
            "min_obstacle_dist_m": collector.min_obstacle if math.isfinite(collector.min_obstacle) else 0.0,
        }
        if collector.poses:
            try:
                pose = _get("http://127.0.0.1:8088", "/api/pose")
                if pose.get("has_pose") and spec["goals"]:
                    gx, gy, gyaw = spec["goals"][-1]
                    metrics["goal_xy_err_m"] = math.hypot(pose["x"] - gx, pose["y"] - gy)
                    metrics["goal_yaw_err_rad"] = abs(bm.angle_diff(pose.get("yaw", 0.0), gyaw))
            except Exception:
                pass
        if len(collector.steer) >= 3:
            dt = max(1e-3, mission_time / max(1, len(collector.steer)))
            metrics["steering_chatter_rms_rad_s2"] = bm.steering_chatter_rms(collector.steer, dt)
        if collector.poses:
            steps = sum(math.hypot(collector.poses[i].x - collector.poses[i - 1].x,
                                   collector.poses[i].y - collector.poses[i - 1].y)
                        for i in range(1, len(collector.poses)))
            metrics["path_length_m"] = steps
        if proc is not None:
            metrics["cpu_core_sec_per_sim_sec"] = _proc_cpu_seconds(proc.pid) / max(mission_time, 1e-3)
        result = bm.evaluate(name, metrics)
        result.commit = _git_commit()
        return result
    finally:
        if collector is not None:
            collector.close()
        if proc is not None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=10)
            except Exception:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except Exception:
                    pass


def self_test() -> list[bm.ScenarioResult]:
    poses = [bm.PoseSample(0.0, 0.0, 0.0), bm.PoseSample(0.1, 0.1, 0.0),
             bm.PoseSample(0.2, 0.2, 0.0)]
    plan = [(0.0, 0.0), (1.0, 0.0)]
    cte = bm.compute_cte(poses, plan)
    assert max(cte) < 1e-9
    assert bm.steering_chatter_rms([0.0, 0.1, 0.2, 0.3, 0.4], 0.1) < 1e-9
    assert bm.steering_chatter_rms([0.0, 0.1, 0.0, 0.1, 0.0], 0.1) > 1.0
    res = bm.evaluate("S1_maze_precision", {
        "cte_p95_m": 0.01, "cte_max_m": 0.02, "goal_xy_err_m": 0.015,
        "goal_yaw_err_rad": 0.02, "collision_count": 0,
    })
    assert res.passed, res.failures
    bad = bm.evaluate("S1_maze_precision", {"cte_p95_m": 0.05, "cte_max_m": 0.09,
                                            "goal_xy_err_m": 0.05, "goal_yaw_err_rad": 0.1,
                                            "collision_count": 1})
    assert not bad.passed
    return [res]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true", help="run all scenarios")
    parser.add_argument("--scenario", choices=sorted(SCENARIOS), action="append")
    parser.add_argument("--out-dir", default=str(ROOT / "docs" / "perf" / "autonomy"))
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--no-launch", action="store_true",
                        help="assume simulation stack is already running")
    parser.add_argument("--allow-no-scan", action="store_true")
    args = parser.parse_args(argv)
    if args.self_test:
        results = self_test()
        print(json.dumps([asdict(r) for r in results], indent=2))
        return 0
    names = sorted(SCENARIOS) if args.all or not args.scenario else args.scenario
    out_dir = pathlib.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []
    for name in names:
        print(f"== {name} ==", flush=True)
        try:
            res = run_scenario(name, args)
        except Exception as exc:
            res = bm.ScenarioResult(commit=_git_commit(), scenario=name,
                                    passed=False, failures=[str(exc)])
        results.append(res)
        (out_dir / f"{name}.json").write_text(
            json.dumps(asdict(res), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(asdict(res), ensure_ascii=False, indent=2), flush=True)
    (out_dir / "summary.md").write_text(bm.to_markdown(results), encoding="utf-8")
    return 0 if all(r.passed for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
