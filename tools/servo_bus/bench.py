"""Synchronised multi-servo sweep test for the Waveshare 25514 bench setup."""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from . import protocol
from .transport import BusError, BusTimeout, SerialServoBus

MAX_SPEED_REGISTER = 0x7FFF
MAX_ACCELERATION = 255
MAX_TORQUE_LIMIT_PERMILLE = 1000


@dataclass(frozen=True)
class SweepConfig:
    ids: tuple[int, ...]
    delta_deg: float = 20.0
    cycles: int = 5
    period_s: float = 1.0
    speed: int = 600
    acceleration: int = 30
    torque_limit_percent: float | None = None
    min_voltage_v: float = 10.5
    max_temperature_c: int = 60
    position_tolerance_steps: int = 30
    hold_torque: bool = False

    def validate(self) -> None:
        if not self.ids:
            raise ValueError("at least one servo id is required")
        if len(set(self.ids)) != len(self.ids):
            raise ValueError("servo ids must be unique")
        for device_id in self.ids:
            if not protocol.MIN_ID <= device_id <= protocol.MAX_ID:
                raise ValueError(f"servo id out of range: {device_id}")
        if not (math.isfinite(self.delta_deg) and 0 < self.delta_deg <= 180):
            raise ValueError("delta_deg must be in (0, 180]")
        if self.cycles < 1:
            raise ValueError("cycles must be at least 1")
        if not (math.isfinite(self.period_s) and self.period_s > 0):
            raise ValueError("period_s must be positive")
        if not 0 <= self.speed <= MAX_SPEED_REGISTER:
            raise ValueError(f"speed must be in 0..{MAX_SPEED_REGISTER}")
        if not 0 <= self.acceleration <= MAX_ACCELERATION:
            raise ValueError(f"acceleration must be in 0..{MAX_ACCELERATION}")
        if self.torque_limit_percent is not None and not (
            math.isfinite(self.torque_limit_percent) and 0 < self.torque_limit_percent <= 100
        ):
            raise ValueError("torque_limit_percent must be in (0, 100]")
        if not (math.isfinite(self.min_voltage_v) and self.min_voltage_v >= 0):
            raise ValueError("min_voltage_v must be >= 0")
        if not 0 <= self.max_temperature_c <= 255:
            raise ValueError("max_temperature_c must be in 0..255")
        if self.position_tolerance_steps < 0:
            raise ValueError("position_tolerance_steps must be >= 0")


@dataclass(frozen=True)
class SweepSample:
    leg: int
    cycle: int
    phase: str
    target_step: int
    telemetry: protocol.Telemetry
    elapsed_s: float


@dataclass
class ServoSummary:
    device_id: int
    samples: int = 0
    min_voltage_v: float = math.inf
    max_temperature_c: int = 0
    max_current_a: float = 0.0
    max_load_abs_permille: int = 0
    ack_errors: int = 0
    servo_status_errors: int = 0
    position_misses: int = 0


@dataclass
class SweepResult:
    aborted_reason: str | None = None
    elapsed_s: float = 0.0
    legs_completed: int = 0
    send_ms_avg: float = 0.0
    send_ms_max: float = 0.0
    samples: list[SweepSample] = field(default_factory=list)
    per_servo: dict[int, ServoSummary] = field(default_factory=dict)


Progress = Callable[[str], None]


def _factor_steps(delta_deg: float) -> int:
    return round(delta_deg * protocol.STEPS_PER_REV / 360.0)


def _circular_distance(a: int, b: int) -> int:
    diff = abs(a - b)
    return min(diff, protocol.STEPS_PER_REV - diff)


def torque_off(bus: SerialServoBus, ids: tuple[int, ...]) -> None:
    for device_id in ids:
        try:
            bus.write_u8(device_id, protocol.REG_TORQUE_ENABLE, 0, ack=False)
        except (BusError, OSError):
            pass


def verify_torque_ready(bus: SerialServoBus, ids: tuple[int, ...]) -> None:
    for device_id in ids:
        value, error = bus.read_u8(device_id, protocol.REG_TORQUE_ENABLE)
        if error:
            names = ", ".join(protocol.error_names(error)) or "unknown"
            raise BusError(f"servo {device_id} reported {names} while enabling torque")
        if value != 1:
            raise BusError(f"servo {device_id} torque is not enabled (register={value})")


def run_sweep(
    bus: SerialServoBus,
    config: SweepConfig,
    *,
    progress: Progress | None = None,
) -> SweepResult:
    """Sweep all selected servos around their present positions with Sync Write."""
    config.validate()
    result = SweepResult()
    summaries = {device_id: ServoSummary(device_id) for device_id in config.ids}
    result.per_servo = summaries

    try:
        centers: dict[int, int] = {}
        for device_id in config.ids:
            telemetry = bus.read_telemetry(device_id)
            if telemetry.ack_error:
                raise BusError(
                    f"servo {device_id} initial error 0x{telemetry.ack_error:02X}"
                )
            if telemetry.servo_status:
                raise BusError(
                    f"servo {device_id} initial status 0x{telemetry.servo_status:02X}"
                )
            centers[device_id] = telemetry.position_steps

        delta_steps = _factor_steps(config.delta_deg)
        targets: dict[str, dict[int, int]] = {"low": {}, "high": {}}
        for device_id, center in centers.items():
            low = center - delta_steps
            high = center + delta_steps
            if low < 0 or high > protocol.STEPS_PER_REV - 1:
                raise ValueError(
                    f"servo {device_id} at {center} cannot sweep +-{config.delta_deg:g} deg "
                    f"without crossing 0/4095; reduce --delta or reposition the horn"
                )
            targets["low"][device_id] = low
            targets["high"][device_id] = high

        torque_limit = None
        if config.torque_limit_percent is not None:
            torque_limit = round(config.torque_limit_percent * 10)

        for device_id in config.ids:
            bus.write_u8(device_id, protocol.REG_ACCELERATION, config.acceleration)
            bus.write_u16(device_id, protocol.REG_GOAL_SPEED, config.speed)
            if torque_limit is not None:
                bus.write_u16(device_id, protocol.REG_TORQUE_LIMIT, torque_limit)

        # Load the current position before enabling torque so no servo jumps on enable.
        bus.sync_write_u16(
            protocol.REG_GOAL_POSITION,
            [(device_id, centers[device_id]) for device_id in config.ids],
        )
        for device_id in config.ids:
            bus.write_u8(device_id, protocol.REG_TORQUE_ENABLE, 1)
        verify_torque_ready(bus, config.ids)

        legs = config.cycles * 2
        send_ms: list[float] = []
        start = time.monotonic()
        aborted_reason: str | None = None
        leg = 0
        for cycle in range(1, config.cycles + 1):
            for phase in ("low", "high"):
                leg += 1
                phase_targets = targets[phase]
                entries = [(device_id, phase_targets[device_id]) for device_id in config.ids]
                t0 = time.perf_counter()
                bus.sync_write_u16(protocol.REG_GOAL_POSITION, entries)
                send_ms.append((time.perf_counter() - t0) * 1000.0)
                time.sleep(config.period_s)
                for device_id in config.ids:
                    try:
                        telemetry = bus.read_telemetry(device_id)
                    except BusTimeout as exc:
                        aborted_reason = f"telemetry timeout on servo {device_id}: {exc}"
                        break
                    elapsed = time.monotonic() - start
                    result.samples.append(
                        SweepSample(
                            leg=leg,
                            cycle=cycle,
                            phase=phase,
                            target_step=phase_targets[device_id],
                            telemetry=telemetry,
                            elapsed_s=elapsed,
                        )
                    )
                    summary = summaries[device_id]
                    summary.samples += 1
                    summary.min_voltage_v = min(summary.min_voltage_v, telemetry.voltage_v)
                    summary.max_temperature_c = max(summary.max_temperature_c, telemetry.temperature_c)
                    if telemetry.current_a is not None:
                        summary.max_current_a = max(summary.max_current_a, abs(telemetry.current_a))
                    summary.max_load_abs_permille = max(
                        summary.max_load_abs_permille, abs(telemetry.load_permille)
                    )
                    summary.ack_errors += int(telemetry.ack_error != 0)
                    summary.servo_status_errors += int(telemetry.servo_status != 0)
                    if (
                        _circular_distance(telemetry.position_steps, phase_targets[device_id])
                        > config.position_tolerance_steps
                    ):
                        summary.position_misses += 1

                    if telemetry.ack_error:
                        aborted_reason = (
                            f"servo {device_id} ack error 0x{telemetry.ack_error:02X}"
                        )
                    elif telemetry.servo_status:
                        aborted_reason = (
                            f"servo {device_id} status 0x{telemetry.servo_status:02X}"
                        )
                    elif config.min_voltage_v and telemetry.voltage_v < config.min_voltage_v:
                        aborted_reason = (
                            f"servo {device_id} voltage {telemetry.voltage_v:.1f} V "
                            f"< {config.min_voltage_v:.1f} V"
                        )
                    elif telemetry.temperature_c > config.max_temperature_c:
                        aborted_reason = (
                            f"servo {device_id} temperature {telemetry.temperature_c} C "
                            f"> {config.max_temperature_c} C"
                        )
                    if aborted_reason:
                        break
                result.legs_completed = leg
                if progress is not None:
                    min_v = min(s.min_voltage_v for s in summaries.values())
                    max_t = max(s.max_temperature_c for s in summaries.values())
                    max_i = max(s.max_current_a for s in summaries.values())
                    progress(
                        f"leg {leg}/{legs} ({phase}) min_voltage={min_v:.1f}V "
                        f"max_temp={max_t}C max_current={max_i:.2f}A"
                    )
                if aborted_reason:
                    break
            if aborted_reason:
                break

        if aborted_reason:
            result.aborted_reason = aborted_reason
            torque_off(bus, config.ids)
        else:
            center_entries = [(device_id, centers[device_id]) for device_id in config.ids]
            bus.sync_write_u16(protocol.REG_GOAL_POSITION, center_entries)
            time.sleep(config.period_s)
            if not config.hold_torque:
                torque_off(bus, config.ids)
        result.elapsed_s = time.monotonic() - start
        result.send_ms_avg = sum(send_ms) / len(send_ms) if send_ms else 0.0
        result.send_ms_max = max(send_ms) if send_ms else 0.0
        return result
    except BaseException:
        torque_off(bus, config.ids)
        raise
