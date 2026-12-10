#!/usr/bin/env python3
"""ナビの安定性テスト: 固定ゴールを順に投げ、成否・最終誤差・所要時間を記録する。

画像認識を止めないため、走行中も Web UI の認識モニターは ON のままにする。
"""
import argparse
import json
import math
import sys
import time
import urllib.request

BASE = "http://127.0.0.1:8088"
GOALS = [
    (-0.65, 2.60),
    (-0.60, 0.90),
    (0.50, -2.90),
    (0.30, -0.90),
    (-3.20, -0.55),
    (3.20, 1.05),
]
TIMEOUT_S = 180.0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", default=BASE, help="Web UI の URL")
    parser.add_argument("--out", default="/tmp/stability.json")
    parser.add_argument("--goals", help="[[x, y] または [x, y, yaw], ...] の JSON ファイル")
    parser.add_argument("--timeout", type=float, default=TIMEOUT_S)
    parser.add_argument("--post-delay", type=float, default=2.0,
                        help="ゴール間の待ち時間 [s]")
    args = parser.parse_args(argv)
    if not (math.isfinite(args.timeout) and args.timeout > 0.0):
        parser.error("--timeout must be a positive finite number")
    if not (math.isfinite(args.post_delay) and args.post_delay >= 0.0):
        parser.error("--post-delay must be a non-negative finite number")
    base = args.base.rstrip("/")
    # Normalize 2-tuple (x, y) and 3-tuple (x, y, yaw) goals.
    goals = [(goal[0], goal[1], 0.0) for goal in GOALS]
    if args.goals:
        with open(args.goals, encoding="utf-8") as handle:
            loaded = json.load(handle)
        if not isinstance(loaded, list):
            parser.error("--goals JSON must be a list of [x, y] or [x, y, yaw] entries")
        goals = []
        for idx, goal in enumerate(loaded):
            if not isinstance(goal, (list, tuple)) or len(goal) not in (2, 3):
                parser.error(f"--goals entry #{idx} must have length 2 or 3")
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                   for v in goal):
                parser.error(f"--goals entry #{idx} must contain finite numeric values")
            if len(goal) == 2:
                goals.append((float(goal[0]), float(goal[1]), 0.0))
            else:
                goals.append((float(goal[0]), float(goal[1]), float(goal[2])))

    def get(path):
        with urllib.request.urlopen(base + path, timeout=5) as response:
            return json.load(response)

    def post(path, payload):
        data = json.dumps(payload).encode()
        req = urllib.request.Request(base + path, data=data,
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=30) as response:
            return json.load(response)

    results = []
    for idx, goal in enumerate(goals):
        gx, gy, gyaw = goal
        start = time.monotonic()
        started_at = time.time()
        post("/api/nav", {"waypoints": [{"x": gx, "y": gy, "yaw": gyaw}]})
        state = "unknown"
        while time.monotonic() - start < args.timeout:
            time.sleep(1.0)
            st = get("/api/status")
            state = st.get("state", "unknown")
            if state not in ("sending", "navigating", "starting"):
                break
        elapsed = time.monotonic() - start
        pose = get("/api/pose")
        err = None
        if pose.get("has_pose"):
            err = math.hypot(pose["x"] - gx, pose["y"] - gy)
        results.append({"goal": [gx, gy], "yaw": gyaw, "state": state,
                        "seconds": round(elapsed, 1),
                        "started_at": round(started_at, 3),
                        "ended_at": round(time.time(), 3),
                        "final": [round(pose.get("x", 0), 2), round(pose.get("y", 0), 2)],
                        "err_m": None if err is None else round(err, 3)})
        print(json.dumps(results[-1], ensure_ascii=False), flush=True)
        post("/api/cancel", {})
        time.sleep(args.post_delay)

    ok = sum(1 for r in results if r["state"] == "succeeded")
    errs = [r["err_m"] for r in results if r["err_m"] is not None]
    # Guard against empty errs when no pose was sampled so JSON output is still written.
    summary = "err 不明 (姿勢が一度も取れませんでした)"
    if errs:
        summary = f"err max {max(errs):.3f} m  mean {sum(errs) / len(errs):.3f} m"
    print(f"--- success {ok}/{len(results)}  {summary}")
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(results, handle, ensure_ascii=False, indent=1)
    return 0 if ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
