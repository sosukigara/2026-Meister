#!/usr/bin/env python3
"""Profile autonomy stack processes from /proc: per-node/thread CPU, ctxt switches, RSS.

Usage: profile_autonomy_stack.py [--pid PID]... [--match REGEX]... [--duration 5] [--out FILE]
"""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import os
import pathlib
import re
import sys
import time
from typing import Iterable

CLK_TCK = os.sysconf("SC_CLK_TCK")
PAGE_SIZE = os.sysconf("SC_PAGE_SIZE")
DEFAULT_MATCH = (
    r"ros2|component_container|d500_node|serial_bridge|imu_bridge|webnav|gazebo|"
    r"nav2|slam_toolbox|umeonigiri|yolo_grasp"
)

def _read(path: pathlib.Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None

def _parse_stat(path: pathlib.Path) -> dict | None:
    text = _read(path)
    if not text:
        return None
    left = text.find("(")
    right = text.rfind(")")
    if left < 0 or right <= left:
        return None
    comm = text[left + 1:right]
    parts = text[right + 1:].split()
    # Field N (1-based) maps to parts[N - 3] after pid/comm/state prefix.
    try:
        utime = int(parts[11])
        stime = int(parts[12])
        num_threads = int(parts[17])
        rss_pages = int(parts[21])
    except (IndexError, ValueError):
        return None
    return {
        "comm": comm,
        "cpu_ticks": utime + stime,
        "num_threads": num_threads,
        "rss_mb": rss_pages * PAGE_SIZE / (1024.0 * 1024.0),
    }

def _parse_ctxt(status_path: pathlib.Path) -> tuple[int, int]:
    text = _read(status_path) or ""
    vol = nonvol = 0
    for line in text.splitlines():
        if line.startswith("voluntary_ctxt_switches:"):
            vol = int(line.split(":", 1)[1].strip() or 0)
        elif line.startswith("nonvoluntary_ctxt_switches:"):
            nonvol = int(line.split(":", 1)[1].strip() or 0)
    return vol, nonvol

def _cmdline(pid: int) -> str:
    try:
        raw = pathlib.Path(f"/proc/{pid}/cmdline").read_bytes()
        return raw.replace(b"\x00", b" ").decode("utf-8", errors="replace").strip()
    except OSError:
        return ""

def _snapshot(pid: int) -> dict | None:
    base = pathlib.Path(f"/proc/{pid}")
    stat = _parse_stat(base / "stat")
    if stat is None:
        return None
    vol, nonvol = _parse_ctxt(base / "status")
    threads: dict[str, dict] = {}
    try:
        tids = [int(p.name) for p in (base / "task").iterdir() if p.name.isdigit()]
    except OSError:
        tids = []
    for tid in tids:
        tstat = _parse_stat(base / "task" / str(tid) / "stat")
        if tstat is None:
            continue
        tvol, tnonvol = _parse_ctxt(base / "task" / str(tid) / "status")
        threads[str(tid)] = {
            "comm": tstat["comm"],
            "cpu_ticks": tstat["cpu_ticks"],
            "voluntary_ctxt_switches": tvol,
            "nonvoluntary_ctxt_switches": tnonvol,
        }
    return {
        "pid": pid,
        "comm": stat["comm"],
        "cmdline": _cmdline(pid),
        "cpu_ticks": stat["cpu_ticks"],
        "voluntary_ctxt_switches": vol,
        "nonvoluntary_ctxt_switches": nonvol,
        "rss_mb": stat["rss_mb"],
        "threads": threads,
    }

def _find_pids(patterns: Iterable[str]) -> list[int]:
    compiled = [re.compile(p) for p in patterns]
    pids: list[int] = []
    for entry in pathlib.Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        cmd = _cmdline(pid)
        if cmd and any(rx.search(cmd) for rx in compiled):
            pids.append(pid)
    return sorted(pids)

def _collect(pids: list[int]) -> dict[int, dict]:
    return {pid: snap for pid in pids if (snap := _snapshot(pid)) is not None}

def _diff(before: dict[int, dict], after: dict[int, dict], wall_s: float) -> dict:
    processes = []
    total = 0.0
    for pid, end in after.items():
        start = before.get(pid)
        if start is None or wall_s <= 0.0:
            continue
        cpu_delta = end["cpu_ticks"] - start["cpu_ticks"]
        cpu_core_s = cpu_delta / float(CLK_TCK)
        core_ratio = cpu_core_s / wall_s
        total += core_ratio
        threads = []
        for tid, tend in end["threads"].items():
            tstart = start["threads"].get(tid)
            if tstart is None:
                continue
            tcpu = (tend["cpu_ticks"] - tstart["cpu_ticks"]) / float(CLK_TCK)
            threads.append({
                "tid": tid, "comm": tend["comm"], "cpu_core_sec": tcpu,
                "cpu_core_sec_per_wall_sec": tcpu / wall_s,
                "voluntary_ctxt_switches": max(0, tend["voluntary_ctxt_switches"] -
                                               tstart["voluntary_ctxt_switches"]),
                "nonvoluntary_ctxt_switches": max(0, tend["nonvoluntary_ctxt_switches"] -
                                                  tstart["nonvoluntary_ctxt_switches"])})
        processes.append({
            "pid": pid, "comm": end["comm"], "cmdline": end["cmdline"],
            "cpu_core_sec": cpu_core_s, "cpu_core_sec_per_wall_sec": core_ratio,
            "rss_mb": end["rss_mb"],
            "voluntary_ctxt_switches": max(0, end["voluntary_ctxt_switches"] -
                                           start["voluntary_ctxt_switches"]),
            "nonvoluntary_ctxt_switches": max(0, end["nonvoluntary_ctxt_switches"] -
                                              start["nonvoluntary_ctxt_switches"]),
            "threads": sorted(threads, key=lambda t: t["cpu_core_sec_per_wall_sec"],
                              reverse=True)})
    processes.sort(key=lambda p: p["cpu_core_sec_per_wall_sec"], reverse=True)
    return {
        "timestamp": _dt.datetime.now(_dt.timezone.utc).isoformat(),
        "wall_s": wall_s,
        "clk_tck": CLK_TCK,
        "total_core_sec_per_wall_sec": total,
        "processes": processes,
    }

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pid", type=int, action="append", default=[])
    parser.add_argument("--match", action="append", default=[],
                        help="regex matched against /proc/<pid>/cmdline")
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--out", help="write JSON here (default stdout)")
    args = parser.parse_args(argv)

    if args.pid:
        pids = sorted(set(args.pid))
    else:
        pids = _find_pids(args.match or [DEFAULT_MATCH])
    if not pids:
        print("no matching processes found", file=sys.stderr)
        return 1
    t0 = time.monotonic()
    before = _collect(pids)
    if not before:
        print("processes exited before sampling", file=sys.stderr)
        return 1
    time.sleep(max(0.1, args.duration))
    wall_s = time.monotonic() - t0
    after = _collect(list(before.keys()))
    result = _diff(before, after, wall_s)
    out = json.dumps(result, ensure_ascii=False, indent=2)
    if args.out:
        pathlib.Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        pathlib.Path(args.out).write_text(out + "\n", encoding="utf-8")
    else:
        print(out)
    return 0

if __name__ == "__main__":
    sys.exit(main())
