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
import urllib.error
import urllib.request
import datetime
from dataclasses import asdict

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_metrics as bm  # noqa: E402
from bench_collector import Collector, check_scan_not_p13  # noqa: E402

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
        # Inside 10x10 m [-5, 5] enclosure, passing dynamic_obstacle_1 (0.0, -1.3) and dynamic_obstacle_2 (3.0, 1.3).
        "goals": [(-0.60, 0.50, 0.0), (0.50, -2.50, 0.0), (3.20, 0.00, 0.0)],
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


def _proc_tree_cpu(root_pid: int) -> dict[int, tuple[str, float]]:
    """Snapshot descendants of root_pid as {pid: (comm, cpu_core_sec)}."""
    clk = os.sysconf("SC_CLK_TCK")
    stats: dict[int, tuple[int, str, float]] = {}
    for entry in pathlib.Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            raw = (entry / "stat").read_text()
            left, right = raw.find("("), raw.rfind(")")
            comm = raw[left + 1:right]
            parts = raw[right + 1:].split()
            ppid = int(parts[1])
            utime, stime = int(parts[11]), int(parts[12])
            stats[int(entry.name)] = (ppid, comm, (utime + stime) / clk)
        except Exception:
            continue
    descendants: set[int] = {root_pid}
    changed = True
    while changed:
        changed = False
        for pid, (ppid, _, _) in stats.items():
            if ppid in descendants and pid not in descendants:
                descendants.add(pid)
                changed = True
    return {pid: (stats[pid][1], stats[pid][2]) for pid in descendants if pid in stats}


def _wait_api(timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            _get("http://127.0.0.1:8088", "/api/status")
            return True
        except Exception:
            time.sleep(0.5)
    return False


def _wait_nav2_ready(timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            if _get("http://127.0.0.1:8088", "/api/status").get("nav2_ready"):
                return True
        except Exception:
            pass
        time.sleep(0.5)
    return False


def _compute_steering_chatter_rms(samples: list[tuple[float, float, float]]) -> float:
    """Second-derivative RMS of steering angle using real dt inside continuous driving segments.

    Excludes in-place pivot samples (abs(vx) < 0.02) and non-contiguous gaps outside [0.005, 0.1] s.
    """
    if len(samples) < 3:
        return 0.0
    acc = 0.0
    n = 0
    for i in range(1, len(samples) - 1):
        t0, a0, v0 = samples[i - 1]
        t1, a1, v1 = samples[i]
        t2, a2, v2 = samples[i + 1]
        if not (math.isfinite(t0) and math.isfinite(t1) and math.isfinite(t2) and
                math.isfinite(a0) and math.isfinite(a1) and math.isfinite(a2) and
                math.isfinite(v0) and math.isfinite(v1) and math.isfinite(v2)):
            continue
        if abs(v0) < 0.02 or abs(v1) < 0.02 or abs(v2) < 0.02:
            continue
        dt1 = t1 - t0
        dt2 = t2 - t1
        if not (0.005 <= dt1 <= 0.1 and 0.005 <= dt2 <= 0.1):
            continue
        d1 = (a1 - a0) / dt1
        d2 = (a2 - a1) / dt2
        second = 2.0 * (d2 - d1) / (dt1 + dt2)
        acc += second * second
        n += 1
    return math.sqrt(acc / n) if n else 0.0


def _wait_nav_done(timeout_s: float, collector: Collector,
                   proc: subprocess.Popen | None = None) -> str:
    t_post = time.monotonic()
    deadline = t_post + timeout_s
    state = "unknown"
    seen_active = False
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(f"launch process exited prematurely (rc={proc.returncode})")
        collector.spin_once()
        try:
            state = _get("http://127.0.0.1:8088", "/api/status").get("state", "unknown")
        except Exception:
            state = "unknown"
        if state in ("queued", "sending", "starting", "navigating"):
            seen_active = True
        if state in ("succeeded", "failed", "canceled", "cancelled", "completed"):
            return state
        if state == "idle":
            if seen_active:
                return "idle"
            if time.monotonic() - t_post > 5.0:
                return "idle_not_started"
    return f"timeout({state})"


def _drive_goal(gx: float, gy: float, gyaw: float, timeout_s: float,
                collector: Collector,
                proc: subprocess.Popen | None = None) -> str:
    _post("http://127.0.0.1:8088", "/api/nav",
          {"waypoints": [{"x": gx, "y": gy, "yaw": gyaw}]})
    state = _wait_nav_done(timeout_s, collector, proc)
    try:
        _post("http://127.0.0.1:8088", "/api/cancel", {})
    except Exception:
        pass
    return state


def _run_mapping_coverage(timeout_s: float, collector: Collector,
                          proc: subprocess.Popen | None) -> tuple[int, list[str]]:
    """Run Web UI /api/coverage in iterative rounds while SLAM expands /map.

    Note: /api/coverage plans boustrophedon lanes over currently known free space (there is no
    dedicated frontier-exploration endpoint in Web UI), so we iterate up to 5 rounds as new
    scans enlarge the map until known_area_ratio >= 0.90, coverage stops growing, or timeout.
    """
    deadline = time.monotonic() + timeout_s
    infinite_retries = 0
    failures: list[str] = []
    consec_409 = 0
    consec_nav_fail = 0
    prev_ratio = collector.known_area_ratio or 0.0
    rounds = 0
    max_rounds = 5
    while time.monotonic() < deadline and rounds < max_rounds:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(f"launch process exited prematurely (rc={proc.returncode})")
        if (collector.known_area_ratio or 0.0) >= 0.90:
            break
        try:
            resp = _post("http://127.0.0.1:8088", "/api/coverage",
                         {"spacing_m": 0.48, "clearance_m": 0.30, "submit": True})
            consec_409 = 0
        except urllib.error.HTTPError as exc:
            if exc.code == 409:
                consec_409 += 1
                if consec_409 >= 10:
                    infinite_retries += 1
                    failures.append("coverage API returned HTTP 409 (no traversable floor) 10 times")
                    break
                time.sleep(2.0)
                continue
            raise
        if int(resp.get("count", 0)) <= 0:
            failures.append("coverage API returned 0 waypoints")
            break
        rounds += 1
        rem = max(5.0, deadline - time.monotonic())
        state = _wait_nav_done(min(rem, 90.0), collector, proc)
        try:
            _post("http://127.0.0.1:8088", "/api/cancel", {})
        except Exception:
            pass
        if state in ("succeeded", "completed"):
            consec_nav_fail = 0
        else:
            consec_nav_fail += 1
            if consec_nav_fail >= 3:
                infinite_retries += 1
                failures.append(f"coverage navigation failed {consec_nav_fail} times consecutively (last={state})")
                break
        cur_ratio = collector.get_known_area_ratio() or 0.0
        if rounds >= 2 and cur_ratio <= prev_ratio + 0.005:
            break
        prev_ratio = cur_ratio
    return infinite_retries, failures


def run_scenario(name: str, args: argparse.Namespace) -> bm.ScenarioResult:
    spec = SCENARIOS[name]
    world_arg = spec["world"]
    env = os.environ.copy()
    env.update({
        "MEISTER_GL": env.get("MEISTER_GL", "software"),
        "ROS_DOMAIN_ID": env.get("ROS_DOMAIN_ID", "5"),
        "MEISTER_SIM_PROFILE": env.get("MEISTER_SIM_PROFILE", "lite"),
        "MEISTER_GUI": env.get("MEISTER_GUI", "0"),
        "MEISTER_RVIZ": env.get("MEISTER_RVIZ", "0"),
    })
    if env["MEISTER_GL"] == "software":
        env.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
        env.setdefault("GALLIUM_DRIVER", "llvmpipe")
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
        collector.start_spinning()
        if not _wait_api(min(60.0, spec["timeout_s"])):
            raise RuntimeError("Web UI API :8088 did not become ready")
        # P13 guard: wait for a valid scan before sending motion.
        scan_deadline = time.monotonic() + 30.0
        while time.monotonic() < scan_deadline and not collector.is_scan_ok():
            collector.spin_once()
        if not collector.is_scan_ok() and not args.allow_no_scan:
            raise RuntimeError("P13: /scan unavailable or all ranges frozen at 0.092-0.130 m")
        if not _wait_nav2_ready(30.0):
            raise RuntimeError("Nav2 did not become ready")

        collector.mark_mission_start()
        tree_start = _proc_tree_cpu(proc.pid) if proc is not None else {}
        t_start = time.monotonic()
        goal_failures: list[str] = []
        for idx, (gx, gy, gyaw) in enumerate(spec["goals"], start=1):
            state = _drive_goal(gx, gy, gyaw, spec["timeout_s"], collector, proc)
            if state not in ("succeeded", "completed"):
                goal_failures.append(
                    f"goal[{idx}] ({gx:.2f},{gy:.2f}) failed: state={state}")
        infinite_retries = 0
        if spec.get("mapping"):
            infinite_retries, map_failures = _run_mapping_coverage(
                spec["timeout_s"], collector, proc)
            goal_failures.extend(map_failures)
        mission_time = time.monotonic() - t_start
        collector.stop_spinning()
        snap = collector.snapshot()
        sim_time = float(snap["sim_time_s"])
        min_obs = float(snap["min_obstacle"])
        known_ratio = snap["known_area_ratio"]

        metrics: dict[str, float] = bm.cte_stats(snap["cte"])
        metrics.setdefault("cte_p95_m", 0.0)
        metrics.setdefault("cte_max_m", 0.0)
        metrics.update({
            "collision_count": float(snap["collisions"]),
            "replan_count": float(snap["replan_count"]),
            "replan_jump_count": float(snap["replan_jump_count"]),
            "mission_time_s": mission_time,
            "min_obstacle_dist_m": min_obs if math.isfinite(min_obs) else 0.0,
        })
        if sim_time > 0.0:
            metrics["sim_time_s"] = sim_time
        if spec.get("mapping"):
            metrics["known_area_ratio"] = float(known_ratio) if known_ratio is not None else 0.0
            metrics["infinite_retries"] = float(infinite_retries)
        elif known_ratio is not None:
            metrics["known_area_ratio"] = float(known_ratio)
        poses_snap = snap["poses"]
        if poses_snap:
            try:
                pose = _get("http://127.0.0.1:8088", "/api/pose")
                if pose.get("has_pose") and spec["goals"]:
                    gx, gy, gyaw = spec["goals"][-1]
                    metrics["goal_xy_err_m"] = math.hypot(pose["x"] - gx, pose["y"] - gy)
                    metrics["goal_yaw_err_rad"] = abs(bm.angle_diff(pose.get("yaw", 0.0), gyaw))
            except Exception:
                pass
        steer_snap = snap["steer"]
        if len(steer_snap) >= 3:
            metrics["steering_chatter_rms_rad_s2"] = _compute_steering_chatter_rms(steer_snap)
        if poses_snap:
            steps = sum(math.hypot(poses_snap[i].x - poses_snap[i - 1].x,
                                   poses_snap[i].y - poses_snap[i - 1].y)
                        for i in range(1, len(poses_snap)))
            metrics["path_length_m"] = steps
        cpu_by_node: dict[str, float] = {}
        if proc is not None:
            tree_end = _proc_tree_cpu(proc.pid)
            for pid, (comm, cpu_end) in tree_end.items():
                cpu_start = tree_start.get(pid, (comm, 0.0))[1]
                delta = max(0.0, cpu_end - cpu_start)
                cpu_by_node[comm] = cpu_by_node.get(comm, 0.0) + delta
            total_cpu = sum(cpu_by_node.values())
            sim_denom = sim_time if sim_time > 0.0 else max(mission_time, 1e-3)
            metrics["cpu_core_sec_per_sim_sec"] = total_cpu / sim_denom
            metrics["cpu_core_sec_per_wall_sec"] = total_cpu / max(mission_time, 1e-3)
        result = bm.evaluate(name, metrics)
        if goal_failures:
            result.failures.extend(goal_failures)
            result.passed = False
        result.commit = _git_commit()
        if proc is not None:
            result.cpu_per_node = {
                k: v / max(mission_time, 1e-3) for k, v in sorted(cpu_by_node.items())}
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
    # Verify real-dt steering chatter excludes in-place pivot and out-of-range dt gaps.
    ramp_samples = [(0.02 * i, 0.05 * i, 0.25) for i in range(6)]
    assert _compute_steering_chatter_rms(ramp_samples) < 1e-9
    pivot_samples = [(0.02 * i, 1.0 if i % 2 else -1.0, 0.0) for i in range(6)]
    assert _compute_steering_chatter_rms(pivot_samples) == 0.0
    gap_samples = [(0.0, 0.0, 0.2), (0.5, 1.0, 0.2), (1.0, 0.0, 0.2)]
    assert _compute_steering_chatter_rms(gap_samples) == 0.0
    chatter_samples = [(0.02 * i, 0.1 if i % 2 else 0.0, 0.25) for i in range(6)]
    assert _compute_steering_chatter_rms(chatter_samples) > 100.0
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
    parser.add_argument("--out", help="Write combined multi-scenario JSON here")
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
                                    passed=False, failures=[f"{type(exc).__name__}: {exc}"])
        results.append(res)
        (out_dir / f"{name}.json").write_text(
            json.dumps(asdict(res), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(asdict(res), ensure_ascii=False, indent=2), flush=True)
    (out_dir / "summary.md").write_text(bm.to_markdown(results), encoding="utf-8")
    if args.out:
        out_path = pathlib.Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        combined = {
            "commit": _git_commit(),
            "timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "scenarios": [asdict(r) for r in results],
        }
        out_path.write_text(json.dumps(combined, ensure_ascii=False, indent=2) + "\n",
                            encoding="utf-8")
    rc = 0 if all(r.passed for r in results) else 1
    sys.stdout.flush()
    sys.stderr.flush()
    # Skip rclpy/DDS interpreter teardown, which can hang in headless container runs.
    os._exit(rc)


if __name__ == "__main__":
    sys.exit(main())
