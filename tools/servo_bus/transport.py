"""Serial transport for direct FEETECH STS control through a Waveshare 25514."""

from __future__ import annotations

import time
from typing import Protocol, Self

import serial

from . import protocol


class SerialLike(Protocol):
    def write(self, data: bytes) -> int | None: ...

    def read(self, size: int = 1) -> bytes: ...

    def flush(self) -> None: ...

    def reset_input_buffer(self) -> None: ...

    def close(self) -> None: ...


class BusError(Exception):
    """Base class for bus failures."""


class BusTimeout(BusError):
    """No matching status packet arrived before the deadline."""


class ServoError(BusError):
    """A command was acknowledged with non-zero error bits."""

    def __init__(self, status: protocol.StatusPacket) -> None:
        names = ", ".join(protocol.error_names(status.error)) or "unknown"
        super().__init__(f"servo {status.device_id} error 0x{status.error:02X} ({names})")
        self.status = status


class SerialServoBus:
    """Request/response and broadcast helpers over a pyserial-like port."""

    def __init__(
        self,
        ser: SerialLike,
        *,
        response_timeout: float = 0.02,
        inter_frame_s: float = 0.0002,
    ) -> None:
        if response_timeout <= 0:
            raise ValueError("response_timeout must be positive")
        if inter_frame_s < 0:
            raise ValueError("inter_frame_s must not be negative")
        self._ser = ser
        self.response_timeout = response_timeout
        self.inter_frame_s = inter_frame_s

    def close(self) -> None:
        self._ser.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _drain_input(self) -> None:
        self._ser.reset_input_buffer()

    def _write_serial(self, data: bytes) -> None:
        written = self._ser.write(data)
        if written is not None and written != len(data):
            raise BusError(f"short serial write: {written}/{len(data)} bytes")
        self._ser.flush()
        if self.inter_frame_s:
            time.sleep(self.inter_frame_s)

    def _transact(
        self,
        request: bytes,
        expected_id: int,
        expected_data_length: int,
        timeout: float | None,
    ) -> protocol.StatusPacket:
        deadline = time.monotonic() + (self.response_timeout if timeout is None else timeout)
        self._drain_input()
        self._write_serial(request)
        parser = protocol.FrameParser()
        while time.monotonic() < deadline:
            chunk = self._ser.read(1)
            if not chunk:
                continue
            parser.feed(chunk)
            while True:
                status = parser.pop()
                if status is None:
                    break
                # Adapters with local echo replay our request as a status-shaped frame.
                if status.raw == request:
                    continue
                if status.device_id != expected_id:
                    continue
                if status.data_length != expected_data_length:
                    continue
                return status
        raise BusTimeout(
            f"no status from servo {expected_id} within "
            f"{(self.response_timeout if timeout is None else timeout) * 1000:.1f} ms"
        )

    def ping(self, device_id: int, timeout: float | None = None) -> protocol.StatusPacket:
        return self._transact(protocol.build_ping(device_id), device_id, 0, timeout)

    def read(
        self,
        device_id: int,
        address: int,
        length: int,
        timeout: float | None = None,
    ) -> protocol.StatusPacket:
        request = protocol.build_read(device_id, address, length)
        return self._transact(request, device_id, length, timeout)

    def read_u8(self, device_id: int, address: int) -> tuple[int, int]:
        status = self.read(device_id, address, 1)
        return status.data[0], status.error

    def read_u16(self, device_id: int, address: int) -> tuple[int, int]:
        status = self.read(device_id, address, 2)
        return int.from_bytes(status.data, "little"), status.error

    def write(
        self,
        device_id: int,
        address: int,
        data: bytes,
        *,
        ack: bool = False,
        timeout: float | None = None,
    ) -> protocol.StatusPacket | None:
        request = protocol.build_write(device_id, address, data)
        if device_id == protocol.BROADCAST_ID or not ack:
            self._drain_input()
            self._write_serial(request)
            return None
        return self._transact(request, device_id, 0, timeout)

    def write_u8(
        self,
        device_id: int,
        address: int,
        value: int,
        *,
        ack: bool = False,
    ) -> protocol.StatusPacket | None:
        return self.write(device_id, address, bytes((value,)), ack=ack)

    def write_u16(
        self,
        device_id: int,
        address: int,
        value: int,
        *,
        ack: bool = False,
    ) -> protocol.StatusPacket | None:
        return self.write(device_id, address, value.to_bytes(2, "little"), ack=ack)

    def sync_write_u16(self, address: int, entries: list[tuple[int, int]]) -> None:
        for start in range(0, len(entries), protocol.MAX_SYNC_WRITE_U16):
            chunk = entries[start : start + protocol.MAX_SYNC_WRITE_U16]
            request = protocol.build_sync_write_u16(address, chunk)
            self._drain_input()
            self._write_serial(request)

    def scan(
        self,
        first: int = protocol.MIN_ID,
        last: int = protocol.MAX_ID,
        timeout: float | None = None,
    ) -> list[protocol.StatusPacket]:
        found: list[protocol.StatusPacket] = []
        for device_id in range(first, last + 1):
            try:
                # A 1-byte READ response is shorter than its request, avoiding the
                # PING echo ambiguity when error=0x01 (voltage) looks identical.
                found.append(self.read(device_id, protocol.REG_TORQUE_ENABLE, 1, timeout))
            except BusTimeout:
                continue
        return found

    def read_telemetry(
        self,
        device_id: int,
        *,
        include_current: bool = True,
        timeout: float | None = None,
    ) -> protocol.Telemetry:
        lengths = (15, 10) if include_current else (10,)
        last_error: Exception | None = None
        for length in lengths:
            try:
                status = self.read(device_id, protocol.REG_PRESENT_POSITION, length, timeout)
            except BusTimeout as exc:
                last_error = exc
                continue
            return protocol.decode_telemetry(device_id, status.data, status.error)
        if isinstance(last_error, BusTimeout):
            raise last_error
        raise BusTimeout(f"telemetry read failed for servo {device_id}")


def open_serial_bus(
    port: str,
    *,
    baud: int = 1_000_000,
    response_timeout: float = 0.02,
) -> SerialServoBus:
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.001,
        write_timeout=0.2,
    )
    return SerialServoBus(ser, response_timeout=response_timeout)
