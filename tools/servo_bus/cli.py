"""Command line interface for direct PC control of FEETECH STS servos."""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys
import time
from pathlib import Path

from . import protocol
from .bench import (
    SweepConfig,
    SweepResult,
    run_sweep,
    torque_off,
    verify_torque_ready,
)
from .transport import BusError, BusTimeout, SerialServoBus, open_serial_bus
from .zero import (
    DEFAULT_ARM_IDS,
    ZeroAxisResult,
    calibrate_midpoint,
    compute_soft_offsets,
    read_positions,
)

PORT_ENV = "WAVESHARE_25514_PORT"
DEFAULT_BAUD = 1_000_000
DEFAULT_TIMEOUT_MS = 20.0


def resolve_port(explicit: str | None) -> str:
    if explicit:
        return explicit
    env_port = os.environ.get(PORT_ENV, "").strip()
    if env_port:
        return env_port

    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    preferred = [
        path
        for path in by_id
        if any(token in os.path.basename(path).lower() for token in ("ch343", "1a86", "wch"))
    ]
    if by_id:
        if len(preferred) == 1:
            return preferred[0]
        if len(preferred) > 1:
            raise ValueError(
                "multiple Waveshare/CH343 serial devices found: "
                + ", ".join(preferred)
                + f" (pass --port or set {PORT_ENV})"
            )
        raise ValueError(
            "no CH343/WCH serial device found; connected: "
            + ", ".join(by_id)
            + f" (pass --port or set {PORT_ENV})"
        )

    candidates = sorted(set(glob.glob("/dev/ttyUSB*")) | set(glob.glob("/dev/ttyACM*")))
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise ValueError(f"no USB serial device found (pass --port or set {PORT_ENV})")
    raise ValueError(
        "multiple serial devices found: "
        + ", ".join(candidates)
        + f" (pass --port or set {PORT_ENV})"
    )


def _add_connection_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--port", help="serial device (default: env or CH343 auto-detect)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="baud rate (default 1000000)")
    parser.add_argument(
        "--timeout-ms",
        type=float,
        default=DEFAULT_TIMEOUT_MS,
        help="per-request response timeout in milliseconds (default 20)",
    )


def _positive(name: str, value: float) -> float:
    if not (math.isfinite(value) and value > 0):
        raise ValueError(f"{name} must be positive")
    return value


def _open(args: argparse.Namespace) -> SerialServoBus:
    if args.baud <= 0:
        raise ValueError("baud must be positive")
    timeout_s = _positive("timeout-ms", args.timeout_ms) / 1000.0
    port = resolve_port(args.port)
    print(f"port: {port}  baud: {args.baud}  timeout: {args.timeout_ms:g} ms")
    return open_serial_bus(port, baud=args.baud, response_timeout=timeout_s)


def _validate_motion_options(args: argparse.Namespace) -> None:
    if not 0 <= args.speed <= 0x7FFF:
        raise ValueError("speed must be in 0..32767")
    if not 0 <= args.accel <= 255:
        raise ValueError("accel must be in 0..255")
    if args.torque_limit is not None:
        _positive("torque-limit", args.torque_limit)
        if args.torque_limit > 100:
            raise ValueError("torque-limit must be in (0, 100]")
    if hasattr(args, "wait") and not (math.isfinite(args.wait) and args.wait >= 0):
        raise ValueError("wait must be a non-negative finite number")
    if hasattr(args, "period"):
        _positive("period", args.period)


def _telemetry_ok(telemetry: protocol.Telemetry) -> bool:
    return telemetry.ack_error == 0 and telemetry.servo_status == 0


def _current_text(value: float | None) -> str:
    return "-" if value is None else f"{value:.2f}"


def _print_telemetry(telemetry: protocol.Telemetry) -> None:
    print(
        f"{telemetry.device_id:>3} {telemetry.position_deg:>9.2f} "
        f"{telemetry.position_steps:>5} {telemetry.speed_raw:>6} "
        f"{telemetry.load_permille / 10.0:>6.1f} {telemetry.voltage_v:>5.1f} "
        f"{telemetry.temperature_c:>5} {_current_text(telemetry.current_a):>6} "
        f"0x{telemetry.servo_status:02X} 0x{telemetry.ack_error:02X}"
    )


def _print_telemetry_header() -> None:
    print(
        " ID  angle(deg)   pos speed load% volt tempC  currA status err"
    )


def _read_telemetry_or_none(
    bus: SerialServoBus, device_id: int
) -> protocol.Telemetry | None:
    try:
        return bus.read_telemetry(device_id)
    except BusTimeout:
        return None


def _configure_and_enable(
    bus: SerialServoBus,
    ids: tuple[int, ...],
    current_steps: dict[int, int],
    *,
    speed: int,
    acceleration: int,
    torque_limit_percent: float | None,
) -> None:
    torque_limit = (
        None if torque_limit_percent is None else round(torque_limit_percent * 10)
    )
    for device_id in ids:
        bus.write_u8(device_id, protocol.REG_ACCELERATION, acceleration)
        bus.write_u16(device_id, protocol.REG_GOAL_SPEED, speed)
        if torque_limit is not None:
            bus.write_u16(device_id, protocol.REG_TORQUE_LIMIT, torque_limit)
    bus.sync_write_u16(
        protocol.REG_GOAL_POSITION,
        [(device_id, current_steps[device_id]) for device_id in ids],
    )
    for device_id in ids:
        bus.write_u8(device_id, protocol.REG_TORQUE_ENABLE, 1)
    verify_torque_ready(bus, ids)


def scan_command(args: argparse.Namespace) -> int:
    ids = protocol.parse_id_list(args.ids)
    with _open(args) as bus:
        found = []
        for device_id in ids:
            try:
                status = bus.read(device_id, protocol.REG_TORQUE_ENABLE, 1)
            except BusTimeout:
                continue
            found.append(status)
            names = ", ".join(protocol.error_names(status.error)) or "ok"
            print(f"id {device_id:3d}  error=0x{status.error:02X} ({names})")
    if not found:
        print("no servos found")
        return 1
    print(f"found {len(found)} servo(s): " + ", ".join(str(s.device_id) for s in found))
    return 0


def info_command(args: argparse.Namespace) -> int:
    with _open(args) as bus:
        if args.ids:
            ids = protocol.parse_id_list(args.ids)
        else:
            ids = [status.device_id for status in bus.scan()]
        if not ids:
            print("no servos found")
            return 1
        rows: list[protocol.Telemetry] = []
        _print_telemetry_header()
        for device_id in ids:
            telemetry = _read_telemetry_or_none(bus, device_id)
            if telemetry is None:
                print(f"{device_id:>3}  timeout")
                continue
            rows.append(telemetry)
            _print_telemetry(telemetry)
        if args.json:
            print(json.dumps([telemetry.__dict__ for telemetry in rows], indent=2))
        return 0


def move_command(args: argparse.Namespace) -> int:
    _validate_motion_options(args)
    if args.angle is not None and not (math.isfinite(args.angle) and 0 <= args.angle <= 360):
        raise ValueError("angle must be in 0..360 degrees")
    if args.delta is not None and not (math.isfinite(args.delta) and abs(args.delta) <= 180):
        raise ValueError("delta must be finite and within +-180 degrees")
    ids = tuple(protocol.parse_id_list(args.ids))
    with _open(args) as bus:
        current: dict[int, protocol.Telemetry] = {}
        for device_id in ids:
            telemetry = bus.read_telemetry(device_id)
            if not _telemetry_ok(telemetry):
                raise BusError(
                    f"servo {device_id} initial error status=0x{telemetry.servo_status:02X} "
                    f"ack=0x{telemetry.ack_error:02X}"
                )
            current[device_id] = telemetry

        targets: dict[int, int] = {}
        for device_id in ids:
            if args.angle is not None:
                target = protocol.degrees_to_steps(args.angle)
            else:
                target = current[device_id].position_steps + round(
                    args.delta * protocol.STEPS_PER_REV / 360.0
                )
            if not 0 <= target < protocol.STEPS_PER_REV:
                raise ValueError(
                    f"servo {device_id} target {target} is outside 0..{protocol.STEPS_PER_REV - 1}"
                )
            targets[device_id] = target

        print("planned move:")
        for device_id in ids:
            print(
                f"  id {device_id:3d}: {current[device_id].position_steps} -> "
                f"{targets[device_id]} steps"
            )
        if not args.yes:
            print("not moved: re-run with --yes to send the commands")
            return 2

        enabled = False
        try:
            _configure_and_enable(
                bus,
                ids,
                {device_id: current[device_id].position_steps for device_id in ids},
                speed=args.speed,
                acceleration=args.accel,
                torque_limit_percent=args.torque_limit,
            )
            enabled = True
            bus.sync_write_u16(
                protocol.REG_GOAL_POSITION,
                [(device_id, targets[device_id]) for device_id in ids],
            )
            if args.wait:
                time.sleep(args.wait)
            _print_telemetry_header()
            for device_id in ids:
                telemetry = _read_telemetry_or_none(bus, device_id)
                if telemetry is None:
                    print(f"{device_id:>3}  timeout")
                else:
                    _print_telemetry(telemetry)
            if args.torque_off:
                torque_off(bus, ids)
                enabled = False
            return 0
        except BaseException:
            if enabled:
                torque_off(bus, ids)
            raise


def _sweep_ids(args: argparse.Namespace, bus: SerialServoBus) -> tuple[int, ...]:
    if args.ids:
        return tuple(protocol.parse_id_list(args.ids))
    found = [status.device_id for status in bus.scan()]
    if args.count is not None:
        if args.count < 1:
            raise ValueError("--count must be at least 1")
        if len(found) < args.count:
            raise ValueError(f"requested {args.count} servos but found only {len(found)}")
        found = found[: args.count]
    return tuple(found)


def _write_csv(path: Path, result: SweepResult) -> None:
    fields = [
        "elapsed_s",
        "cycle",
        "leg",
        "phase",
        "id",
        "target_step",
        "position_steps",
        "position_deg",
        "speed_raw",
        "load_permille",
        "voltage_v",
        "temperature_c",
        "current_a",
        "servo_status",
        "moving",
        "ack_error",
    ]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for sample in result.samples:
            telemetry = sample.telemetry
            writer.writerow(
                {
                    "elapsed_s": f"{sample.elapsed_s:.6f}",
                    "cycle": sample.cycle,
                    "leg": sample.leg,
                    "phase": sample.phase,
                    "id": telemetry.device_id,
                    "target_step": sample.target_step,
                    "position_steps": telemetry.position_steps,
                    "position_deg": f"{telemetry.position_deg:.3f}",
                    "speed_raw": telemetry.speed_raw,
                    "load_permille": telemetry.load_permille,
                    "voltage_v": f"{telemetry.voltage_v:.1f}",
                    "temperature_c": telemetry.temperature_c,
                    "current_a": (
                        ""
                        if telemetry.current_a is None
                        else f"{telemetry.current_a:.3f}"
                    ),
                    "servo_status": telemetry.servo_status,
                    "moving": int(telemetry.moving),
                    "ack_error": telemetry.ack_error,
                }
            )


def _print_sweep_summary(result: SweepResult) -> None:
    print(
        " ID samples minV  maxT  maxI(A) maxLoad% ackErr statusErr posMiss"
    )
    for device_id in sorted(result.per_servo):
        summary = result.per_servo[device_id]
        print(
            f"{device_id:>3} {summary.samples:>7} {summary.min_voltage_v:>5.1f} "
            f"{summary.max_temperature_c:>5} {summary.max_current_a:>7.2f} "
            f"{summary.max_load_abs_permille / 10.0:>8.1f} "
            f"{summary.ack_errors:>6} {summary.servo_status_errors:>9} "
            f"{summary.position_misses:>7}"
        )
    print(
        f"legs={result.legs_completed} elapsed={result.elapsed_s:.2f}s "
        f"sync_send_ms(avg/max)={result.send_ms_avg:.2f}/{result.send_ms_max:.2f}"
    )
    if result.aborted_reason:
        print(f"ABORTED: {result.aborted_reason}")


def sweep_command(args: argparse.Namespace) -> int:
    _validate_motion_options(args)
    if not (math.isfinite(args.delta) and 0 < args.delta <= 180):
        raise ValueError("delta must be in (0, 180] degrees")
    if args.cycles < 1:
        raise ValueError("cycles must be at least 1")
    if not (math.isfinite(args.min_voltage) and args.min_voltage >= 0):
        raise ValueError("min-voltage must be >= 0")
    if not 0 <= args.max_temp <= 255:
        raise ValueError("max-temp must be in 0..255")
    if args.position_tolerance < 0:
        raise ValueError("position-tolerance must be >= 0")
    with _open(args) as bus:
        ids = _sweep_ids(args, bus)
        if not ids:
            print("no servos found")
            return 1
        print("selected ids: " + ", ".join(str(device_id) for device_id in ids))
        if not args.yes:
            print(
                "not moved: re-run with --yes to sweep "
                f"{len(ids)} servo(s) by +-{args.delta:g} deg"
            )
            return 2
        config = SweepConfig(
            ids=ids,
            delta_deg=args.delta,
            cycles=args.cycles,
            period_s=args.period,
            speed=args.speed,
            acceleration=args.accel,
            torque_limit_percent=args.torque_limit,
            min_voltage_v=args.min_voltage,
            max_temperature_c=args.max_temp,
            position_tolerance_steps=args.position_tolerance,
            hold_torque=args.hold_torque,
        )
        result = run_sweep(bus, config, progress=print)
        _print_sweep_summary(result)
        if args.csv:
            path = Path(args.csv)
            _write_csv(path, result)
            print(f"wrote {path}")
        return 1 if result.aborted_reason else 0


def _print_zero_results(results: list[ZeroAxisResult], *, soft_offset: bool) -> None:
    if soft_offset:
        print(" ID  present_steps  angle(deg)  offset_steps")
        for row in results:
            deg = row.after_steps * 360.0 / protocol.STEPS_PER_REV
            print(f"{row.device_id:>3} {row.after_steps:>14} {deg:>11.2f} {row.delta_from_center:>+13}")
        offsets = ", ".join(str(row.delta_from_center) for row in results)
        print(f"meister_robot.yaml servo_offset_steps: [{offsets}]")
        return

    print(" ID  before   after  delta  result")
    for row in results:
        status = "OK" if row.ok else "NG"
        print(
            f"{row.device_id:>3} {row.before_steps:>7} {row.after_steps:>7} "
            f"{row.delta_from_center:>+6}  {status}"
        )


def zero_command(args: argparse.Namespace) -> int:
    if args.tolerance < 0:
        raise ValueError("tolerance must be >= 0")
    ids = tuple(protocol.parse_id_list(args.ids)) if args.ids else DEFAULT_ARM_IDS
    with _open(args) as bus:
        initial = read_positions(bus, ids)
        print("target ids: " + ", ".join(str(device_id) for device_id in ids))
        _print_telemetry_header()
        for device_id in ids:
            _print_telemetry(initial[device_id])

        # Release torque first so the operator can move joints by hand without fighting the gear train.
        torque_off(bus, ids)
        print("torque OFF for target servo(s).")

        if args.non_interactive:
            if not args.soft_offset and not args.yes:
                print("not calibrated: re-run with --yes in --non-interactive mode")
                return 2
        else:
            print(
                "Move the arm by hand to the zero pose (J1 forward, J2/J3/J4 straight up +Z)."
            )
            while True:
                try:
                    reply = input("[Enter=confirm / r=read / q=cancel]: ").strip().lower()
                except EOFError:
                    print("cancelled")
                    return 0
                if reply == "":
                    break
                if reply == "r":
                    latest = read_positions(bus, ids)
                    _print_telemetry_header()
                    for device_id in ids:
                        _print_telemetry(latest[device_id])
                    continue
                if reply == "q":
                    print("cancelled")
                    return 0
                print("enter empty line to confirm, 'r' to re-read, or 'q' to cancel")

        if args.soft_offset:
            results = compute_soft_offsets(bus, ids)
            _print_zero_results(results, soft_offset=True)
            return 0

        results = calibrate_midpoint(bus, ids, verify_tolerance_steps=args.tolerance)
        _print_zero_results(results, soft_offset=False)

        if args.hold_torque:
            _configure_and_enable(
                bus,
                ids,
                {row.device_id: row.after_steps for row in results},
                speed=600,
                acceleration=30,
                torque_limit_percent=None,
            )
            print("torque ON (holding calibrated position).")

        return 0 if all(row.ok for row in results) else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="PC serial client for FEETECH STS servos via a Waveshare 25514"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    scan = subparsers.add_parser("scan", help="probe servo IDs")
    _add_connection_options(scan)
    scan.add_argument("--ids", default="0-253", help="IDs or ranges (default: 0-253)")
    scan.set_defaults(func=scan_command)

    info = subparsers.add_parser("info", help="read position, load, voltage and temperature")
    _add_connection_options(info)
    info.add_argument("--ids", help="IDs or ranges (default: scan all)")
    info.add_argument("--json", action="store_true", help="also print JSON rows")
    info.set_defaults(func=info_command)

    move = subparsers.add_parser("move", help="move selected servos once")
    _add_connection_options(move)
    move.add_argument("--ids", required=True, help="IDs or ranges")
    target = move.add_mutually_exclusive_group(required=True)
    target.add_argument("--angle", type=float, help="absolute servo angle in degrees (0..360)")
    target.add_argument("--delta", type=float, help="relative angle change from present position")
    move.add_argument("--speed", type=int, default=600, help="goal speed register (0=max)")
    move.add_argument("--accel", type=int, default=30, help="acceleration register (0=max)")
    move.add_argument("--torque-limit", type=float, help="torque limit percent (1..100)")
    move.add_argument("--wait", type=float, default=1.0, help="seconds to wait before reading back")
    move.add_argument("--torque-off", action="store_true", help="release torque after reading back")
    move.add_argument("--yes", action="store_true", help="actually send the move")
    move.set_defaults(func=move_command)

    sweep = subparsers.add_parser("sweep", help="synchronised sweep capacity test")
    _add_connection_options(sweep)
    selection = sweep.add_mutually_exclusive_group()
    selection.add_argument("--ids", help="IDs or ranges (default: scan all)")
    selection.add_argument("--count", type=int, help="use the first N discovered servos")
    sweep.add_argument("--delta", type=float, default=20.0, help="sweep half-angle in degrees")
    sweep.add_argument("--cycles", type=int, default=5, help="number of low/high round trips")
    sweep.add_argument("--period", type=float, default=1.0, help="seconds per low/high leg")
    sweep.add_argument("--speed", type=int, default=600, help="goal speed register (0=max)")
    sweep.add_argument("--accel", type=int, default=30, help="acceleration register (0=max)")
    sweep.add_argument("--torque-limit", type=float, help="torque limit percent (1..100)")
    sweep.add_argument("--min-voltage", type=float, default=10.5, help="abort voltage in volts (0=disable)")
    sweep.add_argument("--max-temp", type=int, default=60, help="abort temperature in C")
    sweep.add_argument(
        "--position-tolerance",
        type=int,
        default=30,
        help="steps counted as reached (default 30)",
    )
    sweep.add_argument("--hold-torque", action="store_true", help="keep torque after returning")
    sweep.add_argument("--csv", help="write per-sample telemetry CSV to this path")
    sweep.add_argument("--yes", action="store_true", help="actually run the sweep")
    sweep.set_defaults(func=sweep_command)

    zero = subparsers.add_parser(
        "zero",
        help="interactive midpoint zero calibration (torque OFF -> align -> Reg 40 = 128)",
    )
    _add_connection_options(zero)
    zero.add_argument(
        "--ids",
        help="IDs or ranges (default: arm bus servos 5,6,7)",
    )
    zero.add_argument(
        "--soft-offset",
        action="store_true",
        help="compute meister_robot.yaml servo_offset_steps without writing EEPROM",
    )
    zero.add_argument(
        "--tolerance",
        type=int,
        default=8,
        help="allowed step error from 2048 after calibration (default 8)",
    )
    zero.add_argument(
        "--hold-torque",
        action="store_true",
        help="enable torque at the calibrated pose after confirming",
    )
    zero.add_argument(
        "--non-interactive",
        action="store_true",
        help="skip the prompt and calibrate immediately (requires --yes unless --soft-offset)",
    )
    zero.add_argument("--yes", action="store_true", help="confirm write in --non-interactive mode")
    zero.set_defaults(func=zero_command)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (BusError, ValueError, OSError) as exc:
        print(f"ERR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
