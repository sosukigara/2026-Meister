#!/usr/bin/env python3
"""Evaluate 6-wheel AS5600+IMU odometry from an MCAP/DB3 ROSBAG against ground truth.

Usage:
  replay_odom_bag.py --bag ROSBAG_DIR [--odom-topic /odom] [--truth-topic /model/umeonigiri_bot/pose]
                     [--out docs/perf/odom-replay.json]
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
from dataclasses import asdict, dataclass

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
except Exception:  # pragma: no cover - allows import/self-test without ROS
    rosbag2_py = None


@dataclass
class Sample:
    t_ns: int
    x: float
    y: float
    yaw: float


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _open_reader(bag: pathlib.Path):
    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(uri=str(bag), storage_id="")
    converter = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr")
    reader.open(storage, converter)
    return reader


def load_samples(bag: pathlib.Path, odom_topic: str, truth_topic: str):
    if rosbag2_py is None:
        raise RuntimeError("rosbag2_py/rclpy not available; source /opt/ros/jazzy/setup.bash")
    reader = _open_reader(bag)
    odom: list[Sample] = []
    truth: list[Sample] = []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == odom_topic:
            msg = deserialize_message(data, Odometry)
            p = msg.pose.pose.position
            odom.append(Sample(t_ns, p.x, p.y, _yaw_from_quat(msg.pose.pose.orientation)))
        elif topic == truth_topic:
            msg = deserialize_message(data, PoseStamped)
            p = msg.pose.position
            truth.append(Sample(t_ns, p.x, p.y, _yaw_from_quat(msg.pose.orientation)))
    return odom, truth


def compute_drift(odom: list[Sample], truth: list[Sample]) -> dict[str, float]:
    if not odom or not truth:
        return {"samples": 0, "position_rms_m": float("inf"), "final_position_err_m": float("inf"),
                "drift_percent": float("inf")}
    # Match nearest timestamps.
    j = 0
    sq = 0.0
    n = 0
    last_err = 0.0
    path_len = 0.0
    prev_truth = truth[0]
    for s in odom:
        while j + 1 < len(truth) and abs(truth[j + 1].t_ns - s.t_ns) <= abs(truth[j].t_ns - s.t_ns):
            j += 1
        t = truth[j]
        err = math.hypot(s.x - t.x, s.y - t.y)
        sq += err * err
        n += 1
        last_err = err
    for i in range(1, len(truth)):
        path_len += math.hypot(truth[i].x - truth[i - 1].x, truth[i].y - truth[i - 1].y)
    # Also sum truth path for every near timestamp to avoid penalising long bags.
    drift = (100.0 * last_err / path_len) if path_len > 0.05 else 0.0
    return {
        "samples": n,
        "position_rms_m": math.sqrt(sq / n) if n else float("inf"),
        "final_position_err_m": last_err,
        "truth_path_length_m": path_len,
        "drift_percent": drift,
    }


def self_test() -> dict[str, float]:
    odom = [Sample(0, 0, 0, 0), Sample(10, 1.0, 0.0, 0), Sample(20, 2.0, 0.1, 0)]
    truth = [Sample(0, 0, 0, 0), Sample(10, 1.0, 0.0, 0), Sample(20, 2.0, 0.0, 0)]
    m = compute_drift(odom, truth)
    assert m["samples"] == 3 and m["final_position_err_m"] > 0.09
    return m


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", help="rosbag2 directory")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--truth-topic", default="/model/umeonigiri_bot/pose")
    parser.add_argument("--out", default="docs/perf/odom-replay.json")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)
    if args.self_test:
        print(json.dumps(self_test(), indent=2))
        return 0
    if not args.bag:
        parser.error("--bag is required unless --self-test")
    bag = pathlib.Path(args.bag)
    if not bag.exists():
        parser.error(f"bag not found: {bag}")
    odom, truth = load_samples(bag, args.odom_topic, args.truth_topic)
    metrics = compute_drift(odom, truth)
    passed = metrics["drift_percent"] < 2.0 and metrics["samples"] > 0
    result = {"bag": str(bag), "passed": passed, "metrics": metrics}
    print(json.dumps(result, indent=2))
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
