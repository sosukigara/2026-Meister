"""Midpoint zero-calibration helpers for FEETECH STS bus servos."""

from __future__ import annotations

import time
from dataclasses import dataclass

from . import protocol
from .transport import BusError, SerialServoBus

# Arm bus servo IDs from ros/config/meister_robot.yaml (J1 yaw=5, J3 elbow=6, J4 wrist=7).
DEFAULT_ARM_IDS: tuple[int, ...] = (5, 6, 7)


@dataclass(frozen=True)
class ZeroAxisResult:
    device_id: int
    before_steps: int
    after_steps: int
    delta_from_center: int
    ok: bool


def signed_offset_from_center(steps: int) -> int:
    """Return signed step offset in [-2048, +2047] relative to CENTER_STEP (2048)."""
    diff = (steps - protocol.CENTER_STEP) % protocol.STEPS_PER_REV
    if diff >= protocol.CENTER_STEP:
        diff -= protocol.STEPS_PER_REV
    return diff


def read_positions(
    bus: SerialServoBus,
    ids: tuple[int, ...],
) -> dict[int, protocol.Telemetry]:
    """Read telemetry for all target IDs, failing fast on any servo error."""
    rows: dict[int, protocol.Telemetry] = {}
    for device_id in ids:
        telemetry = bus.read_telemetry(device_id)
        if telemetry.ack_error != 0 or telemetry.servo_status != 0:
            raise BusError(
                f"servo {device_id} error status=0x{telemetry.servo_status:02X} "
                f"ack=0x{telemetry.ack_error:02X}"
            )
        rows[device_id] = telemetry
    return rows


def calibrate_midpoint(
    bus: SerialServoBus,
    ids: tuple[int, ...],
    *,
    verify_tolerance_steps: int = 8,
    settle_s: float = 0.1,
) -> list[ZeroAxisResult]:
    """Write REG_TORQUE_ENABLE=128 to latch the current physical angle as step 2048."""
    if verify_tolerance_steps < 0:
        raise ValueError("verify_tolerance_steps must be >= 0")
    if settle_s < 0:
        raise ValueError("settle_s must be >= 0")

    before = read_positions(bus, ids)
    for device_id in ids:
        bus.write_u8(
            device_id,
            protocol.REG_TORQUE_ENABLE,
            protocol.TORQUE_CALIBRATE_MIDPOINT,
            ack=False,
        )
    if settle_s > 0:
        time.sleep(settle_s)

    after = read_positions(bus, ids)
    results: list[ZeroAxisResult] = []
    for device_id in ids:
        after_steps = after[device_id].position_steps
        delta = signed_offset_from_center(after_steps)
        results.append(
            ZeroAxisResult(
                device_id=device_id,
                before_steps=before[device_id].position_steps,
                after_steps=after_steps,
                delta_from_center=delta,
                ok=abs(delta) <= verify_tolerance_steps,
            )
        )
    return results


def compute_soft_offsets(
    bus: SerialServoBus,
    ids: tuple[int, ...],
) -> list[ZeroAxisResult]:
    """Compute signed offsets from 2048 for meister_robot.yaml without touching EEPROM."""
    current = read_positions(bus, ids)
    results: list[ZeroAxisResult] = []
    for device_id in ids:
        steps = current[device_id].position_steps
        delta = signed_offset_from_center(steps)
        results.append(
            ZeroAxisResult(
                device_id=device_id,
                before_steps=steps,
                after_steps=steps,
                delta_from_center=delta,
                ok=True,
            )
        )
    return results
