#!/usr/bin/env python3
"""Bench spin test driver for firmware/foc_rover over serial.

Sends the bring-up sequence (channel select, open-loop spin, 3-phase current
probe, AS5600 calibration, and closed-loop velocity ramp with 10 Hz deadman
keepalive) and logs every line the board prints.

Usage:
    python3 tools/foc_spin_test.py --port /dev/serial/by-path/<board> --channel 1
    python3 tools/foc_spin_test.py --port /dev/ttyUSB0 --channel 0 --hold 6 --ramp 1,3,5,8,12

Requires pyserial (pip install pyserial). Board must already run foc_rover.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time
from typing import Protocol

import serial

DEADMAN_PERIOD_S = 0.1  # 10 Hz (>= 5 Hz required by foc_rover 500 ms deadman)
MAX_CLOSED_LOOP_RPS = 12.0
MAX_CURRENT_LIMIT_A = 2.5


class SerialPortLike(Protocol):
    def readline(self) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def flush(self) -> None: ...


def parse_ramp(raw: str) -> list[float]:
    tokens = [tok.strip() for tok in raw.split(",") if tok.strip()]
    if not tokens:
        raise ValueError("ramp must not be empty")
    values: list[float] = []
    for tok in tokens:
        val = float(tok)
        if not math.isfinite(val) or abs(val) > MAX_CLOSED_LOOP_RPS:
            raise ValueError(
                f"ramp setpoint {val!r} out of finite bounds (+-{MAX_CLOSED_LOOP_RPS:.0f} rps)"
            )
        values.append(val)
    return values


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


def expect(
    ser: SerialPortLike,
    token: str,
    timeout_s: float,
    observed: list[str] | None = None,
) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", "replace").strip()
        if line:
            print(f"< {line}", flush=True)
            if observed is not None:
                observed.append(line)
            if token in line:
                return True
    return False


def send(ser: SerialPortLike, cmd: str, quiet: bool = False) -> None:
    if not quiet:
        print(f"> {cmd}", flush=True)
    payload = (cmd + "\n").encode("ascii")
    written = ser.write(payload)
    if written is not None and written != len(payload):
        raise OSError(f"short serial write for {cmd!r}: {written}/{len(payload)} bytes")


_FAULT_RE = re.compile(r"(?:^|\s|#)(?:FAULT|ERR)\b")


def _has_fault(line: str) -> bool:
    return bool(_FAULT_RE.search(line))


def run(
    ser: SerialPortLike,
    channel: int,
    hold_s: float,
    current_limit: float,
    ramp: list[float],
    skip_probe: bool,
) -> int:
    if not expect(ser, "#ROLE", 5.0):
        print("ERR: no #ROLE banner from foc_rover (wrong firmware or baud?)", file=sys.stderr)
        return 1
    drain(ser, 0.5)

    send(ser, f"M {channel}")
    if not expect(ser, f"#CH {channel}", 2.0):
        print(f"ERR: channel M {channel} not acknowledged", file=sys.stderr)
        return 1

    send(ser, "O 1")
    try:
        open_loop_lines: list[str] = []
        ol_end = time.monotonic() + hold_s
        while time.monotonic() < ol_end:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            if line:
                print(f"< {line}", flush=True)
                open_loop_lines.append(line)
                if _has_fault(line):
                    break
        send(ser, "S")
        if not expect(ser, "#STOP", 2.0, observed=open_loop_lines):
            print("ERR: board did not acknowledge #STOP after open-loop spin", file=sys.stderr)
            return 1
        if any(_has_fault(line) for line in open_loop_lines):
            print("ERR: board reported fault/error during open-loop spin", file=sys.stderr)
            return 1
        time.sleep(11.0)  # open-loop 10 s cooldown before next motion

        if not skip_probe:
            send(ser, "I")
            if not expect(ser, "CUR_DRIVE_C", 5.0):
                print("ERR: 3-phase current probe did not complete", file=sys.stderr)
                return 1
            time.sleep(2.5)  # 2 s probe cooldown

        send(ser, "C")
        if not expect(ser, "CAL_OK", 10.0):
            print("ERR: alignment failed (magnet gap / wiring / 12 V supply?)", file=sys.stderr)
            return 1

        send(ser, f"L {current_limit:.2f}")
        if not expect(ser, "CUR_LIM", 2.0):
            print(f"ERR: L {current_limit:.2f} refused", file=sys.stderr)
            return 1

        for rps in ramp:
            print(f"> W {rps} (holding {hold_s:.1f}s at 10 Hz deadman)", flush=True)
            end = time.monotonic() + hold_s
            next_tx = time.monotonic()
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= next_tx:
                    send(ser, f"W {rps}", quiet=True)
                    next_tx = now + DEADMAN_PERIOD_S
                raw = ser.readline()
                if raw:
                    line = raw.decode("ascii", "replace").strip()
                    if line:
                        print(f"< {line}", flush=True)
                        if _has_fault(line):
                            print(f"ERR: board faulted during W {rps}", file=sys.stderr)
                            send(ser, "S")
                            expect(ser, "#STOP", 2.0)
                            return 1
            send(ser, "S")
            if not expect(ser, "#STOP", 2.0):
                print(f"ERR: board did not acknowledge #STOP after W {rps}", file=sys.stderr)
                return 1
            time.sleep(1.0)

        print("OK: sequence complete, check #IOL / CSV telemetry above", flush=True)
        return 0
    finally:
        try:
            send(ser, "S", quiet=True)
        except Exception:
            pass


def main() -> int:
    ap = argparse.ArgumentParser(description="foc_rover bench spin sequence")
    ap.add_argument("--port", required=True, help="serial device, e.g. /dev/serial/by-path/...")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--channel", type=int, choices=[0, 1], default=1, help="motor channel (0=M0, 1=M1)")
    ap.add_argument("--hold", type=float, default=6.0, help="seconds to hold each speed")
    ap.add_argument("--current-limit", type=float, default=1.0, help="closed-loop L limit in amps (0.1-2.5)")
    ap.add_argument("--ramp", default="1,3,5,8,10", help="W setpoints in rps (within +-12)")
    ap.add_argument("--skip-probe", action="store_true", help="skip the I 3-phase current probe")
    args = ap.parse_args()

    if args.baud <= 0:
        print("ERR: baud must be a positive integer", file=sys.stderr)
        return 1
    if not (math.isfinite(args.hold) and args.hold > 0):
        print("ERR: hold must be a positive finite number", file=sys.stderr)
        return 1
    try:
        ramp = parse_ramp(args.ramp)
    except ValueError as exc:
        print(f"ERR: {exc}", file=sys.stderr)
        return 1
    if not (math.isfinite(args.current_limit) and 0.1 <= args.current_limit <= MAX_CURRENT_LIMIT_A):
        print(f"ERR: current-limit must be 0.1-{MAX_CURRENT_LIMIT_A:.1f} A", file=sys.stderr)
        return 1

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as exc:
        print(f"ERR: failed to open {args.port}: {exc}", file=sys.stderr)
        return 1

    try:
        ser.reset_input_buffer()
        return run(ser, args.channel, args.hold, args.current_limit, ramp, args.skip_probe)
    except KeyboardInterrupt:
        print("\nInterrupted; sending emergency stop.", file=sys.stderr)
        return 130
    except serial.SerialException as exc:
        print(f"ERR: serial I/O failure: {exc}", file=sys.stderr)
        return 1
    finally:
        # Always issue an emergency stop before closing, especially on Ctrl-C during open-loop spin.
        try:
            send(ser, "S")
            ser.flush()
        except Exception:
            pass
        ser.close()


if __name__ == "__main__":
    raise SystemExit(main())
