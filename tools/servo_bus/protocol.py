"""FEETECH STS packet codec and telemetry decoding for the Waveshare 25514.

The wire format matches firmware/main_board/include/hal/feetech_sts_registers.h:
[0xFF, 0xFF, id, length, instruction/error, params..., checksum]
where length = instruction/error + params + checksum and
checksum = ~(sum(id..last param)) & 0xFF.
"""

from __future__ import annotations

import struct
from collections.abc import Iterable
from dataclasses import dataclass

HEADER = b"\xff\xff"
BROADCAST_ID = 0xFE
MIN_ID = 0x00
MAX_ID = 0xFD
MAX_PACKET_SIZE = 250
MIN_PACKET_SIZE = 6
MAX_SYNC_WRITE_U16 = (MAX_PACKET_SIZE - 8) // 3

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83

ERR_VOLTAGE = 0x01
ERR_ANGLE = 0x02
ERR_OVERHEAT = 0x04
ERR_OVERCURRENT = 0x08
ERR_OVERLOAD = 0x20
ERROR_NAMES = (
    (ERR_VOLTAGE, "voltage"),
    (ERR_ANGLE, "angle"),
    (ERR_OVERHEAT, "overheat"),
    (ERR_OVERCURRENT, "overcurrent"),
    (ERR_OVERLOAD, "overload"),
)

# FEETECH STS memory map; addresses verified against
# https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/
REG_TORQUE_ENABLE = 40
REG_ACCELERATION = 41
REG_GOAL_POSITION = 42
REG_GOAL_SPEED = 46
REG_TORQUE_LIMIT = 48
REG_PRESENT_POSITION = 56
REG_PRESENT_SPEED = 58
REG_PRESENT_LOAD = 60
REG_PRESENT_VOLTAGE = 62
REG_PRESENT_TEMPERATURE = 63
REG_SERVO_STATUS = 65
REG_MOVING = 66
REG_PRESENT_CURRENT = 69

STEPS_PER_REV = 4096
CENTER_STEP = 2048
CURRENT_AMPS_PER_LSB = 0.0065

TORQUE_OFF = 0
TORQUE_ON = 1
TORQUE_CALIBRATE_MIDPOINT = 128


def compute_checksum(body: bytes) -> int:
    """Return the STS checksum for the bytes from ID through the last parameter."""
    return (~sum(body)) & 0xFF


def build_packet(device_id: int, instruction: int, params: bytes = b"") -> bytes:
    if not 0 <= device_id <= BROADCAST_ID:
        raise ValueError(f"device id out of range: {device_id}")
    length = len(params) + 2
    if length > 255:
        raise ValueError("packet too long")
    body = bytes((device_id, length, instruction)) + params
    packet = HEADER + body + bytes((compute_checksum(body),))
    if len(packet) > MAX_PACKET_SIZE:
        raise ValueError(f"packet is {len(packet)} bytes (max {MAX_PACKET_SIZE})")
    return packet


def build_ping(device_id: int) -> bytes:
    return build_packet(device_id, INST_PING)


def build_read(device_id: int, address: int, length: int) -> bytes:
    if not 1 <= length <= 255:
        raise ValueError(f"read length out of range: {length}")
    return build_packet(device_id, INST_READ, bytes((address & 0xFF, length)))


def build_write(device_id: int, address: int, data: bytes) -> bytes:
    if not data:
        raise ValueError("write data must not be empty")
    return build_packet(device_id, INST_WRITE, bytes((address & 0xFF,)) + bytes(data))


def build_write_u8(device_id: int, address: int, value: int) -> bytes:
    if not 0 <= value <= 0xFF:
        raise ValueError(f"u8 value out of range: {value}")
    return build_write(device_id, address, bytes((value,)))


def build_write_u16(device_id: int, address: int, value: int) -> bytes:
    if not 0 <= value <= 0xFFFF:
        raise ValueError(f"u16 value out of range: {value}")
    return build_write(device_id, address, struct.pack("<H", value))


def build_sync_write_u16(address: int, entries: Iterable[tuple[int, int]]) -> bytes:
    """Build one Sync Write frame for 16-bit little-endian register values."""
    items = list(entries)
    if not items:
        raise ValueError("sync write needs at least one servo")
    if len(items) > MAX_SYNC_WRITE_U16:
        raise ValueError(
            f"sync write has {len(items)} servos (max {MAX_SYNC_WRITE_U16} per frame)"
        )
    params = bytearray((address & 0xFF, 2))
    for device_id, value in items:
        if not MIN_ID <= device_id <= MAX_ID:
            raise ValueError(f"sync write id out of range: {device_id}")
        if not 0 <= value <= 0xFFFF:
            raise ValueError(f"sync write value out of range: {value}")
        params.append(device_id)
        params += struct.pack("<H", value)
    return build_packet(BROADCAST_ID, INST_SYNC_WRITE, bytes(params))


def error_names(error: int) -> list[str]:
    return [name for bit, name in ERROR_NAMES if error & bit]


@dataclass(frozen=True)
class StatusPacket:
    device_id: int
    error: int
    data: bytes
    raw: bytes

    @property
    def has_error(self) -> bool:
        return self.error != 0

    @property
    def data_length(self) -> int:
        return len(self.data)


class FrameParser:
    """Incremental status-packet parser with header resynchronisation."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def clear(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> None:
        self._buf.extend(data)

    def pop(self) -> StatusPacket | None:
        while True:
            start = self._buf.find(HEADER)
            if start < 0:
                if self._buf[-1:] == b"\xff":
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                return None
            if start:
                del self._buf[:start]
            if len(self._buf) < 4:
                return None
            length = self._buf[3]
            if length < 2:
                del self._buf[0]
                continue
            total = length + 4
            if total > MAX_PACKET_SIZE:
                del self._buf[0]
                continue
            if len(self._buf) < total:
                return None
            frame = bytes(self._buf[:total])
            if compute_checksum(frame[2:-1]) != frame[-1]:
                del self._buf[0]
                continue
            del self._buf[:total]
            return StatusPacket(frame[2], frame[4], frame[5:-1], frame)


@dataclass(frozen=True)
class Telemetry:
    device_id: int
    position_raw: int
    position_steps: int
    position_deg: float
    speed_raw: int
    speed_signed: int
    load_raw: int
    load_permille: int
    voltage_v: float
    temperature_c: int
    servo_status: int
    moving: bool
    current_a: float | None
    ack_error: int


def _sign_magnitude(raw: int, sign_bit: int) -> int:
    magnitude = raw & (sign_bit - 1)
    return -magnitude if raw & sign_bit else magnitude


def _position_steps(raw: int) -> int:
    magnitude = raw & 0x7FFF
    signed = -magnitude if raw & 0x8000 else magnitude
    return signed % STEPS_PER_REV


def decode_telemetry(device_id: int, data: bytes, ack_error: int = 0) -> Telemetry:
    """Decode the contiguous Present Position..Present Current register block.

    The STS memory table puts position at 56, speed at 58, load at 60,
    voltage at 62, temperature at 63, status at 65, moving at 66, and current
    at 69. A 10-byte block stops before moving/current; 15 bytes include both.
    """
    if len(data) < 10:
        raise ValueError(f"telemetry block too short: {len(data)} bytes")
    position_raw = struct.unpack_from("<H", data, 0)[0]
    speed_raw = struct.unpack_from("<H", data, 2)[0]
    load_raw = struct.unpack_from("<H", data, 4)[0]
    speed = _sign_magnitude(speed_raw, 0x8000)
    load = _sign_magnitude(load_raw, 0x0400)
    moving = bool(data[10]) if len(data) >= 11 else False
    current: float | None = None
    if len(data) >= 15:
        current_raw = struct.unpack_from("<H", data, 13)[0]
        current = _sign_magnitude(current_raw, 0x8000) * CURRENT_AMPS_PER_LSB
    steps = _position_steps(position_raw)
    return Telemetry(
        device_id=device_id,
        position_raw=position_raw,
        position_steps=steps,
        position_deg=steps * 360.0 / STEPS_PER_REV,
        speed_raw=speed_raw,
        speed_signed=speed,
        load_raw=load_raw,
        load_permille=load,
        voltage_v=data[6] / 10.0,
        temperature_c=data[7],
        servo_status=data[9],
        moving=moving,
        current_a=current,
        ack_error=ack_error,
    )


def degrees_to_steps(degrees: float) -> int:
    steps = round(degrees * STEPS_PER_REV / 360.0)
    return max(0, min(STEPS_PER_REV - 1, steps))


def parse_id_list(raw: str) -> list[int]:
    """Parse comma separated ids and ranges such as `1-4,6,8`."""
    if not raw or not raw.strip():
        raise ValueError("id list must not be empty")
    ids: set[int] = set()
    for token in raw.split(","):
        token = token.strip()
        if not token:
            raise ValueError(f"empty token in id list: {raw!r}")
        if "-" in token:
            first, sep, last = token.partition("-")
            if not sep or not first.isdigit() or not last.isdigit():
                raise ValueError(f"invalid id range: {token!r}")
            start, end = int(first), int(last)
            if start > end:
                raise ValueError(f"id range start exceeds end: {token!r}")
            ids.update(range(start, end + 1))
        elif token.isdigit():
            ids.add(int(token))
        else:
            raise ValueError(f"invalid id: {token!r}")
    for device_id in ids:
        if not MIN_ID <= device_id <= MAX_ID:
            raise ValueError(f"id out of range {MIN_ID}..{MAX_ID}: {device_id}")
    return sorted(ids)
