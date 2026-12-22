#!/usr/bin/env python3
"""Autonomy benchmark metrics: CTE, steering chatter, pass/fail, JSON/Markdown."""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
from dataclasses import asdict, dataclass, field
from typing import Iterable, Sequence

Point = tuple[float, float]


@dataclass
class PoseSample:
    t_s: float
    x: float
    y: float
    yaw: float = 0.0


@dataclass
class ScenarioResult:
    commit: str
    scenario: str
    passed: bool = False
    metrics: dict[str, float] = field(default_factory=dict)
    failures: list[str] = field(default_factory=list)
    cpu_per_node: dict[str, float] = field(default_factory=dict)


SCENARIO_LIMITS: dict[str, dict[str, float]] = {
    "S1_maze_precision": {
        "cte_p95_m": 0.015,
        "cte_max_m": 0.035,
        "goal_xy_err_m": 0.020,
        "goal_yaw_err_rad": 0.035,
        "collision_count": 0,
    },
    "S2_warehouse_long": {
        "cte_p95_m": 0.018,
        "replan_jump_count": 0,
        "collision_count": 0,
    },
    "S3_dynamic_obstacle": {
        "collision_count": 0,
        "min_obstacle_dist_m": 0.08,
    },
    "S4_unknown_explore": {
        "known_area_ratio": 0.90,
        "infinite_retries": 0,
    },
}

LOWER_IS_BETTER = {
    "cte_p95_m", "cte_max_m", "cte_rms_m", "cte_p99_m", "goal_xy_err_m", "goal_yaw_err_rad",
    "steering_chatter_rms_rad_s2", "collision_count", "stuck_recovery_count",
    "replan_jump_count", "infinite_retries", "mission_time_s",
}


def point_to_segment_distance(px: float, py: float, ax: float, ay: float,
                              bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_to_polyline_distance(x: float, y: float, polyline: Sequence[Point]) -> float:
    if not polyline:
        return float("inf")
    if len(polyline) == 1:
        return math.hypot(x - polyline[0][0], y - polyline[0][1])
    return min(
        point_to_segment_distance(x, y, polyline[i][0], polyline[i][1],
                                  polyline[i + 1][0], polyline[i + 1][1])
        for i in range(len(polyline) - 1)
    )


def compute_cte(poses: Sequence[PoseSample], plan: Sequence[Point]) -> list[float]:
    return [point_to_polyline_distance(p.x, p.y, plan) for p in poses]


def cte_stats(cte: Sequence[float]) -> dict[str, float]:
    """CTE statistics recorded by Phase 0 (cte_rms_m / cte_p99_m alongside P95/Max)."""
    vals = [v for v in cte if math.isfinite(v)]
    if not vals:
        return {}
    rms = math.sqrt(sum(v * v for v in vals) / len(vals))
    return {
        "cte_rms_m": rms,
        "cte_p95_m": percentile(vals, 0.95),
        "cte_p99_m": percentile(vals, 0.99),
        "cte_max_m": max(vals),
    }


def cte_summary(poses: Sequence[PoseSample], plan: Sequence[Point]) -> dict[str, float]:
    return cte_stats(compute_cte(poses, plan))


def percentile(values: Iterable[float], q: float) -> float:
    vals = sorted(v for v in values if math.isfinite(v))
    if not vals:
        return 0.0
    if q <= 0.0:
        return vals[0]
    if q >= 1.0:
        return vals[-1]
    idx = (len(vals) - 1) * q
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return vals[lo]
    return vals[lo] + (vals[hi] - vals[lo]) * (idx - lo)


def steering_chatter_rms(angles_rad: Sequence[float], dt_s: float) -> float:
    if len(angles_rad) < 3 or not math.isfinite(dt_s) or dt_s <= 0.0:
        return 0.0
    acc = 0.0
    n = 0
    for i in range(1, len(angles_rad) - 1):
        second = (angles_rad[i + 1] - 2.0 * angles_rad[i] + angles_rad[i - 1]) / (dt_s * dt_s)
        acc += second * second
        n += 1
    return math.sqrt(acc / n) if n else 0.0


def angle_diff(a: float, b: float) -> float:
    return math.remainder(a - b, 2.0 * math.pi)


def evaluate(scenario: str, metrics: dict[str, float]) -> ScenarioResult:
    res = ScenarioResult(commit="", scenario=scenario, metrics=dict(metrics))
    limits = SCENARIO_LIMITS.get(scenario)
    if limits is None:
        res.failures.append(f"unknown scenario: {scenario}")
        return res
    for key, limit in limits.items():
        if key not in metrics:
            res.failures.append(f"missing metric: {key}")
            continue
        value = metrics[key]
        if not math.isfinite(value):
            res.failures.append(f"{key} is not finite")
        elif key in LOWER_IS_BETTER and value > limit:
            res.failures.append(f"{key}={value:.4f} > {limit}")
        elif key not in LOWER_IS_BETTER and value < limit:
            res.failures.append(f"{key}={value:.4f} < {limit}")
    if scenario == "S4_unknown_explore" and "mission_time_baseline_s" in metrics:
        baseline = metrics["mission_time_baseline_s"]
        if baseline > 0.0:
            speedup = 1.0 - metrics.get("mission_time_s", baseline) / baseline
            res.metrics["explore_speedup_ratio"] = speedup
            if speedup < 0.30:
                res.failures.append(f"explore_speedup_ratio={speedup:.3f} < 0.30")
    res.passed = not res.failures
    return res


def diff_against_baseline(current: dict, baseline: dict) -> dict[str, dict]:
    """Per-metric current/baseline ratio; lower-is-better metrics also report improvement_x."""
    diff: dict[str, dict] = {}
    for key, base in baseline.items():
        if key not in current or not isinstance(base, (int, float)):
            continue
        cur = current[key]
        if not isinstance(cur, (int, float)):
            continue
        if not (math.isfinite(float(cur)) and math.isfinite(float(base))):
            continue
        ratio = (float(cur) / float(base)) if base != 0 else None
        entry: dict[str, float | None] = {"current": float(cur), "baseline": float(base),
                                          "ratio": ratio}
        if key in LOWER_IS_BETTER and ratio not in (None, 0.0):
            entry["improvement_x"] = 1.0 / ratio
        diff[key] = entry
    return diff


def format_diff(diff: dict[str, dict]) -> str:
    lines = ["| Metric | Baseline | Current | Ratio |", "| --- | ---: | ---: | ---: |"]
    for key, entry in sorted(diff.items()):
        ratio = "-" if entry.get("ratio") is None else f"{entry['ratio']:.4g}"
        lines.append(f"| {key} | {entry['baseline']:.6g} | {entry['current']:.6g} | {ratio} |")
    return "\n".join(lines) + "\n"


def load_baseline_metrics(path: str, scenario: str) -> dict:
    data = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
    if "scenarios" in data:
        for item in data["scenarios"]:
            if item.get("scenario") == scenario:
                return item.get("metrics", {})
        return {}
    if "metrics" in data:
        return data["metrics"]
    return data


def to_markdown(results: Sequence[ScenarioResult]) -> str:
    lines = ["# Autonomy Benchmark", "", "| Scenario | Passed | Metrics | Failures |",
             "| --- | :---: | --- | --- |"]
    for r in results:
        metrics = ", ".join(
            f"{k}={v:.4g}" if isinstance(v, (int, float)) else
            f"{k}={json.dumps(v, ensure_ascii=False, sort_keys=True)}"
            for k, v in sorted(r.metrics.items()))
        fails = "; ".join(r.failures) if r.failures else "-"
        lines.append(f"| {r.scenario} | {'PASS' if r.passed else 'FAIL'} | {metrics} | {fails} |")
    return "\n".join(lines) + "\n"


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--metrics-json", help="JSON object of measured metrics")
    parser.add_argument("--commit", default="unknown")
    parser.add_argument("--out", help="Write ScenarioResult JSON here")
    parser.add_argument("--markdown", help="Write Markdown report here")
    parser.add_argument("--baseline", help="Baseline JSON to diff against (ScenarioResult or metrics)")
    parser.add_argument("--diff-out", help="Write baseline diff JSON here")
    args = parser.parse_args(argv)
    metrics = {}
    if args.metrics_json:
        metrics = json.loads(pathlib.Path(args.metrics_json).read_text(encoding="utf-8"))
    result = evaluate(args.scenario, metrics)
    result.commit = args.commit
    out = json.dumps(asdict(result), ensure_ascii=False, indent=2)
    print(out)
    if args.out:
        pathlib.Path(args.out).write_text(out + "\n", encoding="utf-8")
    if args.markdown:
        pathlib.Path(args.markdown).write_text(to_markdown([result]), encoding="utf-8")
    if args.baseline:
        baseline = load_baseline_metrics(args.baseline, args.scenario)
        diff = diff_against_baseline(result.metrics, baseline)
        table = format_diff(diff)
        print(table)
        if args.diff_out:
            pathlib.Path(args.diff_out).write_text(
                json.dumps(diff, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0 if result.passed else 1


if __name__ == "__main__":
    sys.exit(main())
