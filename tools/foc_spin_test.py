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
import sys
import time

import serial

DEADMAN_PERIOD_S = 0.1  # 10 Hz (>= 5 Hz required by foc_rover 500 ms deadman)
MAX_CLOSED_LOOP_RPS = 12.0
MAX_CURRENT_LIMIT_A = 2.5


def drain(ser: serial.Serial, duration_s: float) -> list[str]:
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


def expect(ser: serial.Serial, token: str, timeout_s: float) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", "replace").strip()
        if line:
            print(f"< {line}", flush=True)
            if token in line:
                return True
    return False


def send(ser: serial.Serial, cmd: str, quiet: bool = False) -> None:
    if not quiet:
        print(f"> {cmd}", flush=True)
    ser.write((cmd + "\n").encode("ascii"))


def run(
    ser: serial.Serial,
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
    drain(ser, hold_s)
    send(ser, "S")
    expect(ser, "#STOP", 2.0)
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
                    if "#FAULT" in line or "ERR" in line:
                        print(f"ERR: board faulted during W {rps}", file=sys.stderr)
                        send(ser, "S")
                        return 1
        send(ser, "S")
        expect(ser, "#STOP", 2.0)
        time.sleep(1.0)

    print("OK: sequence complete, check #IOL / CSV telemetry above", flush=True)
    return 0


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

    if not (math.isfinite(args.hold) and args.hold > 0):
        print("ERR: hold must be a positive finite number", file=sys.stderr)
        return 1
    ramp = [float(x) for x in args.ramp.split(",") if x.strip()]
    if not ramp or any(not math.isfinite(x) or abs(x) > MAX_CLOSED_LOOP_RPS for x in ramp):
        print(f"ERR: ramp must be finite and within +-{MAX_CLOSED_LOOP_RPS:.0f} rps (firmware clamp)", file=sys.stderr)
        return 1
    if not (math.isfinite(args.current_limit) and 0.1 <= args.current_limit <= MAX_CURRENT_LIMIT_A):
        print(f"ERR: current-limit must be 0.1-{MAX_CURRENT_LIMIT_A:.1f} A", file=sys.stderr)
        return 1

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.reset_input_buffer()
    try:
        return run(ser, args.channel, args.hold, args.current_limit, ramp, args.skip_probe)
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
