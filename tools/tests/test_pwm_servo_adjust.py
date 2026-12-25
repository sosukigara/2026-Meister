"""Unit tests for tools/pwm_servo_adjust.py."""
from __future__ import annotations

import importlib.util
import pathlib
import sys
from types import ModuleType

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent.parent


def _load_module(name: str, rel_path: str) -> ModuleType:
    path = REPO_ROOT / rel_path
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def test_parse_angle_valid_and_bounds() -> None:
    mod = _load_module("test_pwm_servo_adjust_angle", "tools/pwm_servo_adjust.py")
    assert mod.parse_angle("0") == 0.0
    assert mod.parse_angle("90") == 90.0
    assert mod.parse_angle("45.5") == 45.5
    assert mod.parse_angle("180") == 180.0
    for bad in ("-0.1", "180.1", "nan", "inf", "abc", ""):
        with pytest.raises(ValueError):
            mod.parse_angle(bad)


def test_format_angle_command() -> None:
    mod = _load_module("test_pwm_servo_adjust_format", "tools/pwm_servo_adjust.py")
    assert mod.format_angle_command(90.0) == "a 90.0"
    assert mod.format_angle_command(45.5) == "a 45.5"
    assert mod.format_angle_command(0.0) == "a 0.0"


def test_send_and_drain_writes_newline_and_reads_status() -> None:
    mod = _load_module("test_pwm_servo_adjust_send", "tools/pwm_servo_adjust.py")

    class _FakeSerial:
        def __init__(self) -> None:
            self.queue = [b"#PWM pulse=1500us angle=90.0deg\n"]
            self.written: list[bytes] = []

        def readline(self) -> bytes:
            return self.queue.pop(0) if self.queue else b""

        def write(self, data: bytes) -> int:
            self.written.append(data)
            return len(data)

        def flush(self) -> None:
            return None

    fake = _FakeSerial()
    lines = mod.send_and_drain(fake, "a 90", 0.02)
    assert fake.written == [b"a 90\n"]
    assert lines == ["#PWM pulse=1500us angle=90.0deg"]


def test_resolve_port_explicit_and_env(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_module("test_pwm_servo_adjust_port_env", "tools/pwm_servo_adjust.py")
    monkeypatch.delenv("PWM_SERVO_PORT", raising=False)
    assert mod.resolve_port("/dev/ttyUSB3") == "/dev/ttyUSB3"
    monkeypatch.setenv("PWM_SERVO_PORT", "/dev/ttyUSB9")
    assert mod.resolve_port(None) == "/dev/ttyUSB9"


def test_resolve_port_autodetect(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_module("test_pwm_servo_adjust_port_auto", "tools/pwm_servo_adjust.py")
    monkeypatch.delenv("PWM_SERVO_PORT", raising=False)

    def fake_glob(pattern: str) -> list[str]:
        if pattern == "/dev/serial/by-id/*":
            return ["/dev/serial/by-id/usb-ESP32"]
        return []

    monkeypatch.setattr(mod.glob, "glob", fake_glob)
    assert mod.resolve_port(None) == "/dev/serial/by-id/usb-ESP32"

    def fake_tty(pattern: str) -> list[str]:
        if pattern == "/dev/ttyUSB*":
            return ["/dev/ttyUSB0"]
        return []

    monkeypatch.setattr(mod.glob, "glob", fake_tty)
    assert mod.resolve_port(None) == "/dev/ttyUSB0"

    def fake_many(pattern: str) -> list[str]:
        if pattern == "/dev/ttyUSB*":
            return ["/dev/ttyUSB0", "/dev/ttyUSB1"]
        return []

    monkeypatch.setattr(mod.glob, "glob", fake_many)
    with pytest.raises(ValueError, match="multiple serial devices"):
        mod.resolve_port(None)

    monkeypatch.setattr(mod.glob, "glob", lambda pattern: [])
    with pytest.raises(ValueError, match="no USB serial device"):
        mod.resolve_port(None)


def test_main_command_mode_writes_serial(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_module("test_pwm_servo_adjust_cli", "tools/pwm_servo_adjust.py")

    class _FakeSerial:
        def __init__(self) -> None:
            self.written: list[bytes] = []
            self.closed = False

        def readline(self) -> bytes:
            return b""

        def write(self, data: bytes) -> int:
            self.written.append(data)
            return len(data)

        def flush(self) -> None:
            return None

        def close(self) -> None:
            self.closed = True

    fake = _FakeSerial()
    monkeypatch.setattr(mod, "resolve_port", lambda explicit: "/dev/ttyUSB0")
    monkeypatch.setattr(mod.serial, "Serial", lambda *args, **kwargs: fake)
    monkeypatch.setattr(mod, "drain", lambda ser, duration: [])
    monkeypatch.setattr(sys, "argv", ["pwm_servo_adjust.py", "--command", "  mn   900 "])
    assert mod.main() == 0
    assert fake.written == [b"mn 900\n"]
    assert fake.closed
