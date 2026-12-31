#!/usr/bin/env python3
"""Meister IMU bench preview viewer.

Serves a tiny HTTP API and static page for the temporary ESP32-S3 IMU preview
firmware (newline-delimited JSON) and the main firmware FB_IMU binary frames.
Only the Python standard library and pyserial are used.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple
from urllib.parse import urlsplit

try:
    import serial
except ImportError:  # Keep the HTTP side usable even without pyserial.
    serial = None  # type: ignore[assignment]

DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1")
DEFAULT_BAUD = 115200
DEFAULT_HOST = "127.0.0.1"
DEFAULT_HTTP_PORT = 8765

RECONNECT_INTERVAL_S = 1.0
SERIAL_TIMEOUT_S = 0.1
FRESH_AGE_S = 1.0
RATE_WINDOW_S = 2.0
MAX_LINE_BYTES = 65_536

FB_HEADER = b"\xA5\x5A"
FB_FRAME_PAYLOAD_SIZES: Dict[int, int] = {
    0x81: 12,  # FB_STATE
    0x82: 4,   # FB_ERROR
    0x83: 7,   # FB_IMU (int16 yaw + uint8 calib + int16 roll + int16 pitch)
    0x84: 8,   # FB_ARM
    0x85: 8,   # FB_STEER
    0x86: 8,   # FB_HEALTH
}
FB_IMU_TYPE = 0x83


def _log(message: str) -> None:
    print(f"[imu_preview] {message}", flush=True)


def crc8_maxim(data: bytes) -> int:
    """CRC-8/MAXIM: poly 0x31 (reflected 0x8C), init 0x00."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8C
            else:
                crc >>= 1
    return crc & 0xFF


def decode_bno055_calib(raw: int) -> Dict[str, int]:
    """Decode a BNO055 CALIB_STAT byte into the four 0..3 levels."""
    raw &= 0xFF
    return {
        "sys": (raw >> 6) & 0x03,
        "gyro": (raw >> 4) & 0x03,
        "acc": (raw >> 2) & 0x03,
        "mag": raw & 0x03,
    }


def _as_float(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, (int, float)):
        result = float(value)
    elif isinstance(value, str):
        try:
            result = float(value.strip())
        except ValueError:
            return None
    else:
        return None
    return result if math.isfinite(result) else None


def _as_calib_level(value: Any) -> Optional[int]:
    number = _as_float(value)
    if number is None:
        return None
    return max(0, min(3, int(round(number))))


def _normalize_calib(value: Any) -> Optional[Dict[str, int]]:
    """Accept the preview JSON calib object, a [sys,gyro,acc,mag] list, or raw byte."""
    if value is None:
        return None
    if isinstance(value, dict):
        keys = {
            "sys": ("sys", "system"),
            "gyro": ("gyro", "gyroscope"),
            "acc": ("acc", "accel", "accelerometer"),
            "mag": ("mag", "magnetometer"),
        }
        result: Dict[str, int] = {}
        for out_key, aliases in keys.items():
            found = None
            for alias in aliases:
                if alias in value:
                    found = _as_calib_level(value[alias])
                    break
            if found is None:
                return None
            result[out_key] = found
        return result
    if isinstance(value, (list, tuple)):
        if len(value) != 4:
            return None
        levels = [_as_calib_level(item) for item in value]
        if any(level is None for level in levels):
            return None
        return {
            "sys": int(levels[0]),  # type: ignore[arg-type]
            "gyro": int(levels[1]),  # type: ignore[arg-type]
            "acc": int(levels[2]),  # type: ignore[arg-type]
            "mag": int(levels[3]),  # type: ignore[arg-type]
        }
    if isinstance(value, str):
        try:
            raw = int(value.strip(), 0)
        except ValueError:
            return None
        return decode_bno055_calib(raw)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        number = _as_float(value)
        if number is None or number < 0 or number > 255:
            return None
        return decode_bno055_calib(int(number))
    return None


def parse_json_sample(obj: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Convert one preview JSON IMU sample into a normalized sample dict."""
    if not isinstance(obj, dict):
        return None
    if obj.get("type") not in (None, "imu", "sample"):
        return None
    if obj.get("ok") is False:
        return None

    containers: List[Dict[str, Any]] = [obj]
    for nested_key in ("euler", "orientation", "angles", "imu"):
        nested = obj.get(nested_key)
        if isinstance(nested, dict):
            containers.append(nested)

    def pick(*keys: str) -> Any:
        for container in containers:
            for key in keys:
                if key in container:
                    return container[key]
        return None

    yaw = _as_float(pick("yaw", "heading", "yaw_deg", "yaw_degrees"))
    roll = _as_float(pick("roll", "roll_deg", "roll_degrees"))
    pitch = _as_float(pick("pitch", "pitch_deg", "pitch_degrees"))
    if yaw is None:
        return None

    calib = None
    for key in ("calib", "calibration", "cal", "calib_status", "cal_status"):
        if key in obj:
            calib = _normalize_calib(obj[key])
            if calib is not None:
                break
    if calib is None:
        flat = {
            "sys": obj.get("cal_sys", obj.get("calib_sys")),
            "gyro": obj.get("cal_gyro", obj.get("calib_gyro")),
            "acc": obj.get("cal_acc", obj.get("calib_acc")),
            "mag": obj.get("cal_mag", obj.get("calib_mag")),
        }
        if all(value is not None for value in flat.values()):
            calib = _normalize_calib(flat)

    return {
        "source": "json",
        "yaw": yaw % 360.0,
        "roll": roll,
        "pitch": pitch,
        "calib": calib,
    }


def parse_json_event(obj: Any) -> Optional[Tuple[str, Any]]:
    """Classify one JSON object: ('sample', sample), ('boot', obj), ('error', msg)."""
    if not isinstance(obj, dict):
        return None
    event_type = obj.get("type")
    if event_type == "boot":
        return ("boot", obj)
    if event_type == "error":
        stage = obj.get("stage")
        chip = obj.get("chip")
        details = []
        if stage is not None:
            details.append(f"stage={stage}")
        if chip is not None:
            details.append(f"chip={chip}")
        suffix = f" ({', '.join(details)})" if details else ""
        return ("error", f"firmware error{suffix}")
    if event_type not in (None, "imu", "sample"):
        return None
    if obj.get("ok") is False:
        return ("error", "firmware reported imu not ok")
    sample = parse_json_sample(obj)
    if sample is None:
        return None
    return ("sample", sample)


def decode_fb_frame(frame: bytes) -> Optional[Dict[str, Any]]:
    """Validate and decode one complete known FB frame."""
    if len(frame) < 5 or frame[0:2] != FB_HEADER:
        return None
    frame_type = frame[2]
    payload_size = FB_FRAME_PAYLOAD_SIZES.get(frame_type)
    if payload_size is None:
        return None
    total_size = 5 + payload_size
    if len(frame) != total_size:
        return None
    if crc8_maxim(frame[2 : total_size - 1]) != frame[total_size - 1]:
        return None
    decoded: Dict[str, Any] = {
        "type": frame_type,
        "seq": frame[3],
        "payload": bytes(frame[4 : total_size - 1]),
    }
    if frame_type == FB_IMU_TYPE:
        yaw_tenths, calib_raw, roll_tenths, pitch_tenths = struct.unpack_from(
            "<hBhh", decoded["payload"], 0
        )
        # main_board encodes REP-103 CCW yaw; convert to CW heading for the viewer.
        decoded["yaw"] = (360.0 - (yaw_tenths / 10.0)) % 360.0
        decoded["roll"] = roll_tenths / 10.0
        decoded["pitch"] = pitch_tenths / 10.0
        decoded["calib"] = decode_bno055_calib(calib_raw)
    return decoded


def sample_from_fb_frame(frame: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Return an IMU sample for FB_IMU frames; None for all other frame types."""
    if frame.get("type") != FB_IMU_TYPE:
        return None
    yaw = frame.get("yaw")
    calib = frame.get("calib")
    if not isinstance(yaw, (int, float)) or not isinstance(calib, dict):
        return None
    roll = frame.get("roll")
    pitch = frame.get("pitch")
    return {
        "source": "fb_imu",
        "yaw": float(yaw),
        "roll": float(roll) if isinstance(roll, (int, float)) else None,
        "pitch": float(pitch) if isinstance(pitch, (int, float)) else None,
        "calib": calib,
    }


class FbStreamDecoder:
    """Byte-stream decoder for known FB frame types with sliding resync."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.error_count = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> List[Dict[str, Any]]:
        if data:
            self._buf.extend(data)
        frames: List[Dict[str, Any]] = []
        buf = self._buf

        while True:
            if len(buf) < 2:
                if len(buf) == 1 and buf[0] != 0xA5:
                    buf.clear()
                break

            header_at = buf.find(FB_HEADER)
            if header_at < 0:
                if buf[-1] == 0xA5:
                    del buf[:-1]
                else:
                    buf.clear()
                break
            if header_at > 0:
                self.error_count += 1
                del buf[:header_at]

            if len(buf) < 4:
                break

            frame_type = buf[2]
            payload_size = FB_FRAME_PAYLOAD_SIZES.get(frame_type)
            if payload_size is None:
                self.error_count += 1
                del buf[0]
                continue

            total_size = 5 + payload_size
            if len(buf) < total_size:
                break

            frame = bytes(buf[:total_size])
            if crc8_maxim(frame[2:-1]) != frame[-1]:
                self.error_count += 1
                del buf[0]
                continue

            decoded = decode_fb_frame(frame)
            if decoded is not None:
                frames.append(decoded)
            del buf[:total_size]

        return frames


def _parse_json_line(raw: bytes) -> Optional[Dict[str, Any]]:
    line = raw.strip()
    if not line:
        return None
    try:
        obj = json.loads(line.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return None
    return obj if isinstance(obj, dict) else None


class StreamParser:
    """Decode newline JSON, binary FB frames, or both from a byte stream."""

    def __init__(self, mode: str = "auto") -> None:
        if mode not in ("auto", "json", "fb_imu"):
            raise ValueError(f"unsupported mode: {mode}")
        self.mode = mode
        self._buf = bytearray()
        self._fb = FbStreamDecoder()
        self.error_count = 0

    def reset(self) -> None:
        self._buf.clear()
        self._fb.reset()

    def feed(self, data: bytes) -> List[Tuple[str, Dict[str, Any]]]:
        if not data:
            return []
        events: List[Tuple[str, Dict[str, Any]]] = []
        if self.mode == "json":
            self._feed_json(data, events)
        elif self.mode == "fb_imu":
            for frame in self._fb.feed(data):
                events.append(("fb", frame))
        else:
            self._buf.extend(data)
            self._feed_auto(events)
        return events

    def _feed_json(self, data: bytes, events: List[Tuple[str, Dict[str, Any]]]) -> None:
        buf = self._buf
        buf.extend(data)
        while True:
            newline_at = buf.find(b"\n")
            if newline_at < 0:
                if len(buf) > MAX_LINE_BYTES:
                    self.error_count += 1
                    buf.clear()
                break
            raw = bytes(buf[:newline_at])
            del buf[: newline_at + 1]
            obj = _parse_json_line(raw)
            if obj is not None:
                events.append(("json", obj))

    def _feed_auto(self, events: List[Tuple[str, Dict[str, Any]]]) -> None:
        buf = self._buf
        while buf:
            while buf and buf[0] in (0x20, 0x09, 0x0D, 0x0A):
                del buf[0]
            if not buf:
                break

            first = buf[0]
            if first == 0x7B:  # '{'
                newline_at = buf.find(b"\n")
                if newline_at < 0:
                    if len(buf) > MAX_LINE_BYTES:
                        self.error_count += 1
                        buf.clear()
                    break
                raw = bytes(buf[:newline_at])
                del buf[: newline_at + 1]
                obj = _parse_json_line(raw)
                if obj is not None:
                    events.append(("json", obj))
                continue

            if first == 0xA5:
                if len(buf) == 1:
                    break
                if buf[1] == 0x5A:
                    if len(buf) < 4:
                        break
                    frame_type = buf[2]
                    payload_size = FB_FRAME_PAYLOAD_SIZES.get(frame_type)
                    if payload_size is None:
                        self.error_count += 1
                        del buf[0]
                        continue
                    total_size = 5 + payload_size
                    if len(buf) < total_size:
                        break
                    frame = bytes(buf[:total_size])
                    if crc8_maxim(frame[2:-1]) != frame[-1]:
                        self.error_count += 1
                        del buf[0]
                        continue
                    del buf[:total_size]
                    decoded = decode_fb_frame(frame)
                    if decoded is not None:
                        events.append(("fb", decoded))
                    continue
                self.error_count += 1
                del buf[0]
                continue

            next_brace = buf.find(b"{", 1)
            next_header = buf.find(FB_HEADER, 1)
            candidates = [idx for idx in (next_brace, next_header) if idx >= 0]
            if not candidates:
                if buf[-1] == 0xA5 and len(buf) > 1:
                    buf[:] = b"\xA5"
                else:
                    buf.clear()
                break
            next_at = min(candidates)
            self.error_count += 1
            del buf[:next_at]


class ImuState:
    """Thread-safe snapshot of the freshest decoded IMU sample."""

    def __init__(self, mode: str = "auto") -> None:
        self.mode = mode
        self._lock = threading.Lock()
        self._port: str = ""
        self._port_open = False
        self._error: Optional[str] = None
        self._source: Optional[str] = None
        self._yaw: Optional[float] = None
        self._roll: Optional[float] = None
        self._pitch: Optional[float] = None
        self._calib: Optional[Dict[str, int]] = None
        self._last_sample_mono: Optional[float] = None
        self._last_sample_wall: Optional[float] = None
        self._sample_times: Deque[float] = deque(maxlen=400)

    def set_port(self, port: Optional[str], is_open: bool, error: Optional[str]) -> None:
        with self._lock:
            if port is not None:
                self._port = port
            self._port_open = bool(is_open)
            self._error = error

    def set_error(self, message: Optional[str]) -> None:
        with self._lock:
            self._error = message

    def handle_boot(self) -> None:
        with self._lock:
            self._error = None
            self._source = None
            self._yaw = None
            self._roll = None
            self._pitch = None
            self._calib = None
            self._last_sample_mono = None
            self._last_sample_wall = None
            self._sample_times.clear()

    def update_sample(self, sample: Dict[str, Any]) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        with self._lock:
            source = sample.get("source")
            if source != self._source:
                self._calib = None
            self._source = source
            self._yaw = sample.get("yaw")
            self._roll = sample.get("roll")
            self._pitch = sample.get("pitch")
            calib = sample.get("calib")
            self._calib = calib if isinstance(calib, dict) else self._calib
            self._error = None
            self._last_sample_mono = now_mono
            self._last_sample_wall = now_wall
            self._sample_times.append(now_mono)
            cutoff = now_mono - RATE_WINDOW_S
            while self._sample_times and self._sample_times[0] < cutoff:
                self._sample_times.popleft()

    def snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            cutoff = now - RATE_WINDOW_S
            while self._sample_times and self._sample_times[0] < cutoff:
                self._sample_times.popleft()

            rate_hz = 0.0
            if len(self._sample_times) >= 2:
                span = self._sample_times[-1] - self._sample_times[0]
                if span > 1e-9:
                    rate_hz = (len(self._sample_times) - 1) / span

            age_s: Optional[float] = None
            if self._last_sample_mono is not None:
                age_s = max(0.0, now - self._last_sample_mono)
            age_ms: Optional[int] = None if age_s is None else int(round(age_s * 1000.0))
            connected = age_s is not None and age_s < FRESH_AGE_S

            calib = None
            if self._calib is not None:
                calib = {
                    "sys": int(self._calib.get("sys", 0)),
                    "gyro": int(self._calib.get("gyro", 0)),
                    "acc": int(self._calib.get("acc", 0)),
                    "mag": int(self._calib.get("mag", 0)),
                }

            return {
                "ok": bool(self._port_open and self._error is None),
                "connected": bool(connected),
                "source": self._source,
                "port": self._port,
                "rate_hz": round(rate_hz, 2),
                "age_ms": age_ms,
                "yaw": self._yaw,
                "roll": self._roll,
                "pitch": self._pitch,
                "calib": calib,
                "error": self._error,
                "port_open": bool(self._port_open),
                "mode": self.mode,
                "timestamp": self._last_sample_wall,
            }


def resolve_port(explicit_port: Optional[str]) -> Optional[str]:
    if explicit_port:
        return explicit_port
    for candidate in DEFAULT_PORTS:
        if os.path.exists(candidate):
            return candidate
    return None


def serial_worker(
    state: ImuState,
    explicit_port: Optional[str],
    baud: int,
    mode: str,
    stop_event: threading.Event,
) -> None:
    if serial is None:
        state.set_port(explicit_port, False, "pyserial is not installed")
        _log("pyserial is not installed; serial input disabled")
        return

    waiting_logged = False

    while not stop_event.is_set():
        port = resolve_port(explicit_port)
        if not port:
            state.set_port(None, False, "serial port not found")
            if not waiting_logged:
                _log(
                    "no serial port found (checked "
                    + ", ".join(DEFAULT_PORTS)
                    + "); retrying every 1s"
                )
                waiting_logged = True
            stop_event.wait(RECONNECT_INTERVAL_S)
            continue

        if not os.path.exists(port):
            state.set_port(port, False, f"serial port not found: {port}")
            if not waiting_logged:
                _log(f"waiting for {port}; retrying every 1s")
                waiting_logged = True
            stop_event.wait(RECONNECT_INTERVAL_S)
            continue

        try:
            ser = serial.Serial(port=port, baudrate=baud, timeout=SERIAL_TIMEOUT_S)
        except Exception as exc:  # pyserial raises several platform-specific errors
            state.set_port(port, False, f"cannot open {port}: {exc}")
            if not waiting_logged:
                _log(f"cannot open {port}: {exc}; retrying every 1s")
                waiting_logged = True
            stop_event.wait(RECONNECT_INTERVAL_S)
            continue

        waiting_logged = False
        state.set_port(port, True, None)
        _log(f"serial open {port} @ {baud} (mode={mode})")

        parser = StreamParser(mode)
        boot_logged = False
        try:
            while not stop_event.is_set():
                try:
                    pending = ser.in_waiting
                    data = ser.read(min(512, pending) if pending > 0 else 1)
                except Exception as exc:
                    _log(f"serial read error on {port}: {exc}")
                    state.set_port(port, False, f"serial read error: {exc}")
                    break

                if data:
                    for kind, payload in parser.feed(data):
                        if kind == "json":
                            event = parse_json_event(payload)
                            if event is None:
                                continue
                            event_type, value = event
                            if event_type == "sample":
                                state.update_sample(value)
                            elif event_type == "error":
                                state.set_error(str(value))
                            elif event_type == "boot" and not boot_logged:
                                boot_logged = True
                                _log(
                                    "firmware boot "
                                    f"chip={value.get('chip')} mode={value.get('mode')}"
                                )
                                state.handle_boot()
                        elif kind == "fb":
                            frame = payload
                            if frame.get("type") == FB_IMU_TYPE:
                                sample = sample_from_fb_frame(frame)
                                if sample is not None:
                                    state.update_sample(sample)
                else:
                    if not os.path.exists(port):
                        _log(f"serial port disappeared: {port}")
                        state.set_port(port, False, "serial port disconnected")
                        break
        except Exception as exc:
            _log(f"serial loop error on {port}: {exc}")
            state.set_port(port, False, f"serial error: {exc}")
        finally:
            try:
                ser.close()
            except Exception:
                pass
            if state.snapshot().get("port_open"):
                state.set_port(port, False, "serial port closed")

        if not stop_event.is_set():
            stop_event.wait(RECONNECT_INTERVAL_S)


class ImuHttpServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class ImuHttpHandler(BaseHTTPRequestHandler):
    server_version = "MeisterImuPreview/1.0"

    def log_message(self, fmt: str, *args: Any) -> None:
        # Polling is 20 Hz; keep stdout quiet.
        return

    def _send(
        self,
        status: int,
        body: bytes = b"",
        content_type: Optional[str] = None,
        extra_headers: Optional[Dict[str, str]] = None,
    ) -> None:
        self.send_response(status)
        if content_type is not None:
            self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if extra_headers:
            for key, value in extra_headers.items():
                self.send_header(key, value)
        self.end_headers()
        if body and self.command != "HEAD":
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def _route(self) -> None:
        path = urlsplit(self.path).path
        if path == "/api/imu":
            state: ImuState = self.server.imu_state  # type: ignore[attr-defined]
            payload = state.snapshot()
            body = json.dumps(
                payload, separators=(",", ":"), allow_nan=False
            ).encode("utf-8")
            self._send(200, body, "application/json; charset=utf-8")
            return

        if path in ("/", "/index.html"):
            index_path: Path = self.server.index_path  # type: ignore[attr-defined]
            try:
                body = index_path.read_bytes()
            except OSError:
                self._send(404, b"web/index.html not found\n", "text/plain; charset=utf-8")
                return
            self._send(200, body, "text/html; charset=utf-8")
            return

        if path == "/favicon.ico":
            self._send(204)
            return

        self._send(404, b"not found\n", "text/plain; charset=utf-8")

    def do_GET(self) -> None:  # noqa: N802 (BaseHTTPRequestHandler API)
        self._route()

    def do_HEAD(self) -> None:  # noqa: N802
        self._route()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Meister IMU bench preview viewer (stdlib + pyserial)"
    )
    parser.add_argument(
        "--port",
        default=None,
        help=(
            "serial port; default: $MSTE_IMU_PORT, then first existing of "
            + ", ".join(DEFAULT_PORTS)
        ),
    )
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--http-port", type=int, default=DEFAULT_HTTP_PORT, dest="http_port")
    parser.add_argument(
        "--mode",
        choices=("auto", "json", "fb_imu"),
        default="auto",
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.baud <= 0:
        parser.error("--baud must be positive")
    if not 0 <= args.http_port <= 65535:
        parser.error("--http-port must be 0..65535")

    explicit_port = args.port or os.environ.get("MSTE_IMU_PORT") or None
    initial_port = resolve_port(explicit_port)
    state = ImuState(mode=args.mode)

    if explicit_port:
        state.set_port(
            explicit_port,
            False,
            None if os.path.exists(explicit_port) else f"serial port not found: {explicit_port}",
        )
    elif initial_port:
        state.set_port(initial_port, False, "serial port not open")
    else:
        state.set_port("", False, "serial port not found")

    _log(f"mode={args.mode} baud={args.baud}")
    if explicit_port:
        suffix = "" if os.path.exists(explicit_port) else " (not present; retrying)"
        _log(f"serial port: {explicit_port}{suffix}")
    elif initial_port:
        _log(f"serial port: {initial_port} (auto-detected)")
    else:
        _log("serial port: none found; auto-detecting every 1s")

    try:
        server = ImuHttpServer((args.host, args.http_port), ImuHttpHandler)
    except OSError as exc:
        print(
            f"[imu_preview] cannot bind http://{args.host}:{args.http_port}: {exc}",
            file=sys.stderr,
            flush=True,
        )
        return 1

    server.imu_state = state  # type: ignore[attr-defined]
    server.index_path = Path(__file__).resolve().parent / "web" / "index.html"  # type: ignore[attr-defined]

    actual_port = int(server.server_address[1])
    display_host = "127.0.0.1" if args.host in ("0.0.0.0", "::") else args.host
    url = f"http://{display_host}:{actual_port}/"
    _log(f"serving {url}")
    _log(f"API {url}api/imu")

    stop_event = threading.Event()
    thread = threading.Thread(
        target=serial_worker,
        args=(state, explicit_port, args.baud, args.mode, stop_event),
        name="imu-serial",
        daemon=True,
    )
    thread.start()

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        server.server_close()
        thread.join(timeout=2.0)
        _log("stopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
