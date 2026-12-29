"""Tests for the Waveshare 25514 direct-PC servo tooling."""

from __future__ import annotations

import pathlib
import struct
import sys

import pytest

TOOLS_DIR = pathlib.Path(__file__).resolve().parent.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from servo_bus import cli, protocol
from servo_bus.bench import SweepConfig, run_sweep
from servo_bus.transport import BusTimeout, SerialServoBus


def _status(servo_id: int, error: int, data: bytes = b"") -> bytes:
    body = bytes((servo_id, len(data) + 2, error)) + data
    return b"\xff\xff" + body + bytes((protocol.compute_checksum(body),))


class FakeServo:
    def __init__(self, servo_id: int) -> None:
        self.id = servo_id
        self.registers = bytearray(256)
        self.registers[40] = 0
        self.registers[41] = 0
        self.registers[42:44] = struct.pack("<H", 2048)
        self.registers[46:48] = struct.pack("<H", 600)
        self.registers[48:50] = struct.pack("<H", 1000)
        self.registers[56:58] = struct.pack("<H", 2048)
        self.registers[58:60] = struct.pack("<H", 0)
        self.registers[60:62] = struct.pack("<H", 0)
        self.registers[62] = 120
        self.registers[63] = 30
        self.registers[65] = 0
        self.registers[66] = 0
        self.registers[69:71] = struct.pack("<H", 100)
        self.response_level = 1

    def set_word(self, address: int, value: int) -> None:
        self.registers[address : address + 2] = struct.pack("<H", value)

    def set_present(self, position: int) -> None:
        self.set_word(56, position)


class FakeSerial:
    """In-memory STS bus used by the transport and CLI tests."""

    def __init__(self, servos: list[FakeServo], *, echo: bool) -> None:
        self.servos = {servo.id: servo for servo in servos}
        self.echo = echo
        self.rx = bytearray()
        self.writes: list[bytes] = []
        self.sync_writes: list[tuple[int, list[tuple[int, int]]]] = []

    def reset_input_buffer(self) -> None:
        self.rx.clear()

    def write(self, data: bytes) -> int:
        self.writes.append(bytes(data))
        if self.echo:
            self.rx.extend(data)
        self._handle(bytes(data))
        return len(data)

    def flush(self) -> None:
        return None

    def read(self, size: int = 1) -> bytes:
        if not self.rx:
            return b""
        chunk = bytes(self.rx[:size])
        del self.rx[:size]
        return chunk

    def close(self) -> None:
        return None

    def _reply(self, servo_id: int, error: int, data: bytes = b"") -> None:
        self.rx.extend(_status(servo_id, error, data))

    def _handle(self, packet: bytes) -> None:
        if len(packet) < 6 or packet[0] != 0xFF or packet[1] != 0xFF:
            raise AssertionError(f"bad request frame: {packet.hex()}")
        device_id = packet[2]
        instruction = packet[4]
        params = packet[5:-1]
        if protocol.compute_checksum(packet[2:-1]) != packet[-1]:
            raise AssertionError(f"bad request checksum: {packet.hex()}")
        if instruction == protocol.INST_PING:
            if device_id in self.servos:
                self._reply(device_id, 0)
            return
        if instruction == protocol.INST_READ:
            servo = self.servos.get(device_id)
            if servo is None:
                return
            address, count = params[0], params[1]
            self._reply(device_id, 0, bytes(servo.registers[address : address + count]))
            return
        if instruction == protocol.INST_WRITE:
            servo = self.servos.get(device_id)
            if servo is None:
                return
            address = params[0]
            data = params[1:]
            self._write_register(servo, address, data)
            if servo.response_level != 0:
                self._reply(device_id, 0)
            return
        if instruction == protocol.INST_SYNC_WRITE:
            address, data_len = params[0], params[1]
            entries: list[tuple[int, int]] = []
            pos = 2
            while pos < len(params):
                entry_id = params[pos]
                value_bytes = params[pos + 1 : pos + 1 + data_len]
                value = int.from_bytes(value_bytes, "little")
                entries.append((entry_id, value))
                servo = self.servos.get(entry_id)
                if servo is not None:
                    self._write_register(servo, address, value_bytes)
                pos += 1 + data_len
            self.sync_writes.append((address, entries))
            return
        raise AssertionError(f"unexpected instruction 0x{instruction:02X}")

    @staticmethod
    def _write_register(servo: FakeServo, address: int, data: bytes) -> None:
        servo.registers[address : address + len(data)] = data
        if address == protocol.REG_GOAL_POSITION and len(data) == 2:
            servo.set_word(protocol.REG_PRESENT_POSITION, int.from_bytes(data, "little"))
        elif (
            address == protocol.REG_TORQUE_ENABLE
            and len(data) == 1
            and data[0] == protocol.TORQUE_CALIBRATE_MIDPOINT
        ):
            servo.set_word(protocol.REG_PRESENT_POSITION, protocol.CENTER_STEP)
            servo.registers[protocol.REG_TORQUE_ENABLE] = protocol.TORQUE_OFF


def _bus(serial: FakeSerial) -> SerialServoBus:
    return SerialServoBus(serial, response_timeout=0.005, inter_frame_s=0)


def test_packet_builders_match_firmware_golden_vectors() -> None:
    assert protocol.build_ping(1) == bytes.fromhex("ffff010201fb")
    assert protocol.build_read(5, 55, 1) == bytes.fromhex("ffff0504023701bc")
    assert protocol.build_read(5, 55, 2) == bytes.fromhex("ffff0504023702bb")
    assert protocol.build_write(5, 42, b"\x00") == bytes.fromhex("ffff0504032a00c9")
    assert protocol.build_write_u16(5, 42, 1000) == bytes.fromhex("ffff0505032ae803dd")
    assert protocol.build_sync_write_u16(42, [(5, 0x03E8), (6, 0)]) == bytes.fromhex(
        "fffffe0a832a0205e80306000052"
    )
    assert protocol.compute_checksum(bytes((0x01, 0x02, 0x01))) == 0xFB


def test_sync_write_rejects_too_many_servos() -> None:
    entries = [(index, 0) for index in range(1, protocol.MAX_SYNC_WRITE_U16 + 2)]
    with pytest.raises(ValueError, match="max"):
        protocol.build_sync_write_u16(42, entries)


def test_frame_parser_accepts_sdk_golden_status_packets() -> None:
    parser = protocol.FrameParser()
    parser.feed(bytes.fromhex("ffff0503085a95"))
    status = parser.pop()
    assert status is not None
    assert status.device_id == 5
    assert status.error == 0x08
    assert status.data == b"\x5a"
    assert parser.pop() is None

    parser.feed(bytes.fromhex("ffff060200f7"))
    status = parser.pop()
    assert status is not None
    assert status.device_id == 6
    assert status.error == 0
    assert status.data == b""


def test_frame_parser_resynchronises_after_garbage_and_bad_checksum() -> None:
    parser = protocol.FrameParser()
    parser.feed(b"\x00\xff\xff\x05\x03\x08\x5a\x94" + bytes.fromhex("ffff060200f7"))
    status = parser.pop()
    assert status is not None
    assert status.device_id == 6
    assert status.error == 0


def test_decode_telemetry_scales_position_voltage_temperature_and_current() -> None:
    data = bytearray(15)
    data[0:2] = struct.pack("<H", 2048)
    data[2:4] = struct.pack("<H", 0)
    data[4:6] = struct.pack("<H", 0)
    data[6] = 120
    data[7] = 31
    data[9] = 0
    data[10] = 1
    data[13:15] = struct.pack("<H", 100)
    telemetry = protocol.decode_telemetry(3, bytes(data), ack_error=0)
    assert telemetry.position_steps == 2048
    assert telemetry.position_deg == pytest.approx(180.0)
    assert telemetry.voltage_v == pytest.approx(12.0)
    assert telemetry.temperature_c == 31
    assert telemetry.current_a == pytest.approx(0.65)
    assert telemetry.moving is True

    data[4:6] = struct.pack("<H", 0x0400 | 325)
    data[13:15] = struct.pack("<H", 0x8000 | 200)
    telemetry = protocol.decode_telemetry(3, bytes(data))
    assert telemetry.load_permille == -325
    assert telemetry.current_a == pytest.approx(-1.3)


def test_decode_telemetry_requires_position_block() -> None:
    with pytest.raises(ValueError, match="too short"):
        protocol.decode_telemetry(1, b"\x00" * 9)


def test_parse_id_list_supports_ranges_and_rejects_invalid_values() -> None:
    assert protocol.parse_id_list("0-4, 6,8") == [0, 1, 2, 3, 4, 6, 8]
    for bad in ("", "254", "1-", "4-1", "abc", "1,foo"):
        with pytest.raises(ValueError):
            protocol.parse_id_list(bad)


def test_ping_skips_adapter_echo_and_detects_only_present_servos() -> None:
    serial = FakeSerial([FakeServo(1)], echo=True)
    bus = _bus(serial)
    assert bus.ping(1).device_id == 1
    with pytest.raises(BusTimeout):
        bus.ping(2)
    assert [status.device_id for status in bus.scan(1, 3)] == [1]


def test_ping_without_echo_still_works() -> None:
    serial = FakeSerial([FakeServo(4)], echo=False)
    status = _bus(serial).ping(4)
    assert status.device_id == 4
    assert status.error == 0


def test_read_write_and_sync_write_chunking() -> None:
    servos = [FakeServo(servo_id) for servo_id in range(1, 82)]
    serial = FakeSerial(servos, echo=True)
    bus = _bus(serial)
    bus.write_u8(1, protocol.REG_ACCELERATION, 12)
    assert servos[0].registers[protocol.REG_ACCELERATION] == 12
    value, error = bus.read_u8(1, protocol.REG_ACCELERATION)
    assert (value, error) == (12, 0)
    bus.sync_write_u16(
        protocol.REG_GOAL_POSITION,
        [(servo.id, 1000 + servo.id) for servo in servos],
    )
    assert [len(entries) for _, entries in serial.sync_writes] == [80, 1]
    assert servos[-1].registers[protocol.REG_GOAL_POSITION : 42 + 2] == struct.pack(
        "<H", 1081
    )


def test_sweep_runs_all_legs_and_releases_torque() -> None:
    servos = [FakeServo(1), FakeServo(2)]
    serial = FakeSerial(servos, echo=True)
    config = SweepConfig(
        ids=(1, 2),
        delta_deg=10,
        cycles=2,
        period_s=0.001,
        min_voltage_v=10.5,
    )
    result = run_sweep(_bus(serial), config)
    assert result.aborted_reason is None
    assert result.legs_completed == 4
    assert [summary.samples for summary in result.per_servo.values()] == [4, 4]
    assert [summary.position_misses for summary in result.per_servo.values()] == [0, 0]
    assert all(servo.registers[protocol.REG_TORQUE_ENABLE] == 0 for servo in servos)


def test_sweep_aborts_on_low_voltage_and_releases_torque() -> None:
    servos = [FakeServo(1), FakeServo(2)]
    servos[1].registers[protocol.REG_PRESENT_VOLTAGE] = 100
    serial = FakeSerial(servos, echo=True)
    config = SweepConfig(
        ids=(1, 2),
        delta_deg=10,
        cycles=2,
        period_s=0.001,
        min_voltage_v=10.5,
    )
    result = run_sweep(_bus(serial), config)
    assert result.aborted_reason is not None
    assert "voltage" in result.aborted_reason
    assert result.legs_completed == 1
    assert all(servo.registers[protocol.REG_TORQUE_ENABLE] == 0 for servo in servos)


def test_sweep_rejects_targets_that_would_cross_encoder_wrap() -> None:
    servo = FakeServo(1)
    servo.set_present(10)
    serial = FakeSerial([servo], echo=False)
    config = SweepConfig(ids=(1,), delta_deg=5, cycles=1, period_s=0.001)
    with pytest.raises(ValueError, match="0/4095"):
        run_sweep(_bus(serial), config)
    assert servo.registers[protocol.REG_TORQUE_ENABLE] == 0


def test_move_refuses_without_yes(monkeypatch: pytest.MonkeyPatch) -> None:
    serial = FakeSerial([FakeServo(1)], echo=True)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))
    assert cli.main(["move", "--port", "fake", "--ids", "1", "--delta", "10"]) == 2
    assert serial.sync_writes == []


def test_move_sends_sync_goal_after_yes(monkeypatch: pytest.MonkeyPatch) -> None:
    servo = FakeServo(1)
    serial = FakeSerial([servo], echo=True)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))
    rc = cli.main(
        [
            "move",
            "--port",
            "fake",
            "--ids",
            "1",
            "--delta",
            "10",
            "--wait",
            "0",
            "--yes",
        ]
    )
    assert rc == 0
    goal_writes = [entries for address, entries in serial.sync_writes if address == 42]
    assert goal_writes[-1] == [(1, 2048 + round(10 * 4096 / 360))]


def test_sweep_command_writes_csv(monkeypatch: pytest.MonkeyPatch, tmp_path: pathlib.Path) -> None:
    serial = FakeSerial([FakeServo(1)], echo=False)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))
    csv_path = tmp_path / "sweep.csv"
    rc = cli.main(
        [
            "sweep",
            "--port",
            "fake",
            "--ids",
            "1",
            "--cycles",
            "1",
            "--period",
            "0.001",
            "--csv",
            str(csv_path),
            "--yes",
        ]
    )
    assert rc == 0
    lines = csv_path.read_text(encoding="utf-8").splitlines()
    assert lines[0].startswith("elapsed_s,cycle,leg,phase,id,target_step")
    assert len(lines) == 3


def test_zero_command_interactive_calibrates_default_arm_ids(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    servos = [FakeServo(5), FakeServo(6), FakeServo(7)]
    servos[0].set_present(1800)
    servos[1].set_present(2300)
    servos[2].set_present(1950)
    for servo in servos:
        servo.registers[protocol.REG_TORQUE_ENABLE] = protocol.TORQUE_ON
    serial = FakeSerial(servos, echo=True)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))
    answers = iter(["r", ""])
    monkeypatch.setattr("builtins.input", lambda _prompt="": next(answers))

    rc = cli.main(["zero", "--port", "fake"])
    assert rc == 0
    for servo in servos:
        assert struct.unpack_from("<H", servo.registers, 56)[0] == protocol.CENTER_STEP
        assert servo.registers[protocol.REG_TORQUE_ENABLE] == protocol.TORQUE_OFF
    out = capsys.readouterr().out
    assert "torque OFF" in out
    assert "OK" in out


def test_zero_command_cancel_does_not_write_midpoint(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    servos = [FakeServo(5), FakeServo(6), FakeServo(7)]
    servos[0].set_present(1500)
    serial = FakeSerial(servos, echo=False)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))
    monkeypatch.setattr("builtins.input", lambda _prompt="": "q")

    rc = cli.main(["zero", "--port", "fake"])
    assert rc == 0
    assert struct.unpack_from("<H", servos[0].registers, 56)[0] == 1500


def test_zero_command_soft_offset_reports_yaml_values(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    servos = [FakeServo(5), FakeServo(6), FakeServo(7)]
    servos[0].set_present(2048 + 42)
    servos[1].set_present(2048 - 100)
    servos[2].set_present(2048)
    serial = FakeSerial(servos, echo=False)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))

    rc = cli.main(["zero", "--port", "fake", "--soft-offset", "--non-interactive"])
    assert rc == 0
    assert struct.unpack_from("<H", servos[0].registers, 56)[0] == 2048 + 42
    out = capsys.readouterr().out
    assert "meister_robot.yaml servo_offset_steps: [42, -100, 0]" in out


def test_zero_command_non_interactive_requires_yes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    servos = [FakeServo(5), FakeServo(6), FakeServo(7)]
    servos[0].set_present(1700)
    serial = FakeSerial(servos, echo=False)
    monkeypatch.setattr(cli, "open_serial_bus", lambda *args, **kwargs: _bus(serial))

    rc = cli.main(["zero", "--port", "fake", "--non-interactive"])
    assert rc == 2
    assert struct.unpack_from("<H", servos[0].registers, 56)[0] == 1700
