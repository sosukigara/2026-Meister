#!/usr/bin/env python3
"""PC serial client for firmware/pwm_servo_adjust.

Sends angle commands (`a <deg>`) to the PWM_SERVO adjustment firmware and prints
the board's `#PWM ...` status lines.

Usage:
    python3 tools/pwm_servo_adjust.py --port /dev/ttyUSB0 --angle 90
    python3 tools/pwm_servo_adjust.py --port /dev/ttyUSB0 --angle 45.5 --wait 0.5
    python3 tools/pwm_servo_adjust.py --port /dev/ttyUSB0 --command "mn 900"
    python3 tools/pwm_servo_adjust.py --port /dev/ttyUSB0 --interactive

--port can be omitted when PWM_SERVO_PORT is set or exactly one USB serial
device exists. Requires pyserial (same dependency as tools/foc_spin_test.py).
In interactive mode a bare number is sent as an angle; other firmware commands
(c, s, i, + 2, mn 900, ...) can be typed through unchanged.
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import re
import sys
import time
from typing import Protocol

import serial

ANGLE_MIN_DEG = 0.0
ANGLE_MAX_DEG = 180.0
INITIAL_DRAIN_S = 1.0  # ESP32 auto-reset on serial open takes ~0.5-0.9 s.
_NUMBER_RE = re.compile(r"^\d+(?:\.\d+)?$")
_PORT_ENV = "PWM_SERVO_PORT"


class SerialPortLike(Protocol):
    def readline(self) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def flush(self) -> None: ...


def parse_angle(raw: str) -> float:
    """Parse and bound an angle in degrees (0..180)."""
    try:
        value = float(raw)
    except ValueError as exc:
        raise ValueError(f"angle must be a number, got {raw!r}") from exc
    if not math.isfinite(value):
        raise ValueError(f"angle must be finite, got {raw!r}")
    if not (ANGLE_MIN_DEG <= value <= ANGLE_MAX_DEG):
        raise ValueError(
            f"angle {value:g} out of range ({ANGLE_MIN_DEG:g}..{ANGLE_MAX_DEG:g} deg)"
        )
    return value


def format_angle_command(angle: float) -> str:
    """Firmware accepts one decimal place reliably (`a 90.0`)."""
    return f"a {angle:.1f}"


def resolve_port(explicit: str | None) -> str:
    """Resolve the serial port from --port, PWM_SERVO_PORT, or a single USB device."""
    if explicit:
        return explicit
    env_port = os.environ.get(_PORT_ENV, "").strip()
    if env_port:
        return env_port
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    if len(by_id) == 1:
        return by_id[0]
    candidates = by_id or sorted(
        set(glob.glob("/dev/ttyUSB*")) | set(glob.glob("/dev/ttyACM*"))
    )
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise ValueError(
            f"no USB serial device found (set {_PORT_ENV} or pass --port)"
        )
    raise ValueError(
        "multiple serial devices found: "
        + ", ".join(candidates)
        + " (pass --port or set "
        + _PORT_ENV
        + ")"
    )


def drain(ser: SerialPortLike, duration_s: float) -> list[str]:
    lines: list[str] = []
    end = time.monotonic() + duration_s
    while time.monotonic() < end:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", "replace").strip()
        if line:
            print(f"< {line}", flush=True)
            lines.append(line)
    return lines


def send_and_drain(ser: SerialPortLike, line: str, wait_s: float) -> list[str]:
    command = line.strip()
    print(f"> {command}", flush=True)
    ser.write((command + "\n").encode("ascii"))
    ser.flush()
    return drain(ser, wait_s)


def run_interactive(ser: SerialPortLike, wait_s: float) -> int:
    print("angle> 0-180 (bare number = angle), c=neutral, s=sweep, i=status, q=quit")
    print("        other firmware commands pass through (e.g. mn 900, + 2, on)")
    while True:
        try:
            raw = input("angle> ")
        except EOFError:
            print()
            return 0
        line = raw.strip()
        if not line:
            continue
        low = line.lower()
        if low in ("q", "quit", "exit"):
            return 0
        if line == "?":
            print("  bare number : send `a <deg>` (0..180)")
            print("  c           : neutral")
            print("  s           : toggle min<->max sweep")
            print("  q           : quit")
            print("  anything else is sent to the firmware as-is (e.g. `i`, `mn 900`)")
            continue
        if _NUMBER_RE.match(line):
            try:
                angle = parse_angle(line)
            except ValueError as exc:
                print(f"ERR: {exc}", file=sys.stderr)
                continue
            send_and_drain(ser, format_angle_command(angle), wait_s)
        else:
            send_and_drain(ser, line, wait_s)


def main() -> int:
    ap = argparse.ArgumentParser(description="PWM_SERVO adjustment serial client")
    ap.add_argument(
        "--port",
        help=f"serial device, e.g. /dev/ttyUSB0 (default: ${_PORT_ENV} or auto-detect)",
    )
    ap.add_argument("--baud", type=int, default=115200, help="baud rate (default 115200)")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--angle", metavar="DEG", help="send one angle command (0..180) and exit")
    mode.add_argument("--command", metavar="LINE", help="send one raw firmware command and exit")
    mode.add_argument("--interactive", action="store_true", help="interactive command prompt")
    ap.add_argument(
        "--wait",
        type=float,
        default=0.35,
        help="seconds to read board output after each command (default 0.35)",
    )
    args = ap.parse_args()

    if args.baud <= 0:
        print("ERR: baud must be a positive integer", file=sys.stderr)
        return 1
    if not (math.isfinite(args.wait) and args.wait >= 0.0):
        print("ERR: wait must be a non-negative finite number", file=sys.stderr)
        return 1

    angle: float | None = None
    if args.angle is not None:
        try:
            angle = parse_angle(args.angle)
        except ValueError as exc:
            print(f"ERR: {exc}", file=sys.stderr)
            return 1
    command: str | None = None
    if args.command is not None:
        command = " ".join(args.command.split())
        if not command:
            print("ERR: --command must not be empty", file=sys.stderr)
            return 1

    try:
        port = resolve_port(args.port)
    except ValueError as exc:
        print(f"ERR: {exc}", file=sys.stderr)
        return 1

    try:
        ser = serial.Serial(port, args.baud, timeout=0.05)
    except serial.SerialException as exc:
        print(f"ERR: failed to open {port}: {exc}", file=sys.stderr)
        return 1

    try:
        drain(ser, INITIAL_DRAIN_S)
        if command is not None:
            send_and_drain(ser, command, args.wait)
            return 0
        if angle is not None:
            send_and_drain(ser, format_angle_command(angle), args.wait)
            return 0
        return run_interactive(ser, args.wait)
    except KeyboardInterrupt:
        print("\nInterrupted; servo keeps its last commanded angle.", file=sys.stderr)
        return 130
    except serial.SerialException as exc:
        print(f"ERR: serial I/O failure: {exc}", file=sys.stderr)
        return 1
    finally:
        ser.close()


if __name__ == "__main__":
    raise SystemExit(main())
