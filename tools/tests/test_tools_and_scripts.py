"""Unit tests for Python tooling in tools/ and scripts/."""
from __future__ import annotations

import copy
import importlib.util
import math
import pathlib
import struct
import sys
from collections import OrderedDict
from types import ModuleType

import numpy as np
import pytest
import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent.parent


def _load_module(name: str, rel_path: str) -> ModuleType:
    path = REPO_ROOT / rel_path
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


# ---------------------------------------------------------------------------
# tools/gen_config.py
# ---------------------------------------------------------------------------

def test_gen_config_matches_committed_header() -> None:
    gen_config = _load_module("test_gen_config", "tools/gen_config.py")
    cfg = yaml.safe_load(gen_config.YAML_PATH.read_text(encoding="utf-8"))
    generated = gen_config.gen_header(cfg)
    committed = gen_config.H_OUT.read_text(encoding="utf-8")
    assert generated == committed


def test_gen_config_validation_rejects_bad_inputs() -> None:
    gen_config = _load_module("test_gen_config_val", "tools/gen_config.py")
    base_cfg = yaml.safe_load(gen_config.YAML_PATH.read_text(encoding="utf-8"))

    with pytest.raises(ValueError, match="mapping"):
        gen_config.gen_header(["not-a-dict"])

    bad_range = copy.deepcopy(base_cfg)
    bad_range["protocol"]["ranges"]["velocity"] = [100, -100]
    with pytest.raises(ValueError, match="velocity"):
        gen_config.gen_header(bad_range)

    bad_servo = copy.deepcopy(base_cfg)
    bad_servo["pwm"]["servo_min_us"] = 2500
    bad_servo["pwm"]["servo_max_us"] = 500
    with pytest.raises(ValueError, match="servo_min_us"):
        gen_config.gen_header(bad_servo)

    bad_endian = copy.deepcopy(base_cfg)
    bad_endian["bus"]["endianness"] = "middle"
    with pytest.raises(ValueError, match="endianness"):
        gen_config.gen_header(bad_endian)

    bad_gpio = copy.deepcopy(base_cfg)
    bad_gpio["uart"]["proto_rx_pin"] = 6
    with pytest.raises(ValueError, match="forbidden"):
        gen_config.gen_header(bad_gpio)

    bad_input_only = copy.deepcopy(base_cfg)
    bad_input_only["uart"]["proto_tx_pin"] = 34
    with pytest.raises(ValueError, match="input-only"):
        gen_config.gen_header(bad_input_only)

    bad_direction = copy.deepcopy(base_cfg)
    bad_direction["bus"]["servo_direction"]["steering"][0] = 2
    with pytest.raises(ValueError, match="servo_direction.steering"):
        gen_config.gen_header(bad_direction)

    bad_offset = copy.deepcopy(base_cfg)
    bad_offset["bus"]["servo_offset_steps"]["arm"][1] = 5000
    with pytest.raises(ValueError, match="servo_offset_steps.arm"):
        gen_config.gen_header(bad_offset)


# ---------------------------------------------------------------------------
# tools/foc_spin_test.py
# ---------------------------------------------------------------------------

class _FakeSerial:
    def __init__(self, reply_map: dict[str, list[bytes]], initial: list[bytes]) -> None:
        self._reply_map = reply_map
        self._queue: list[bytes] = list(initial)
        self.written: list[str] = []

    def readline(self) -> bytes:
        if self._queue:
            return self._queue.pop(0)
        return b""

    def write(self, data: bytes) -> int:
        cmd = data.decode("ascii").strip()
        self.written.append(cmd)
        if cmd in self._reply_map:
            self._queue.extend(self._reply_map[cmd])
        return len(data)

    def flush(self) -> None:
        return None


def test_foc_parse_ramp_validation() -> None:
    foc = _load_module("test_foc_spin", "tools/foc_spin_test.py")
    assert foc.parse_ramp("1, -3.5, 12") == [1.0, -3.5, 12.0]

    for bad in ("", " , ", "13", "-12.1", "nan", "inf", "abc"):
        with pytest.raises(ValueError):
            foc.parse_ramp(bad)

    assert foc._has_fault("#FAULT overcurrent")
    assert foc._has_fault("ERR timeout")
    assert not foc._has_fault("CURRENT=1.2A INTERRUPT=0")


def test_foc_run_aborts_on_open_loop_fault(monkeypatch: pytest.MonkeyPatch) -> None:
    foc = _load_module("test_foc_fault", "tools/foc_spin_test.py")
    monkeypatch.setattr(foc.time, "sleep", lambda _s: None)
    fake = _FakeSerial(
        reply_map={
            "M 1": [b"#CH 1\n"],
            "O 1": [b"#FAULT overcurrent\n"],
            "S": [b"#STOP\n"],
        },
        initial=[b"#ROLE rover\n"],
    )
    rc = foc.run(fake, channel=1, hold_s=0.05, current_limit=1.0, ramp=[1.0], skip_probe=True)
    assert rc == 1
    assert "O 1" in fake.written
    assert "S" in fake.written


def test_foc_run_aborts_on_fault_seen_while_waiting_for_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    foc = _load_module("test_foc_late_fault", "tools/foc_spin_test.py")
    monkeypatch.setattr(foc.time, "sleep", lambda _s: None)
    fake = _FakeSerial(
        reply_map={
            "M 1": [b"#CH 1\n"],
            "O 1": [b"#OK\n"],
            "S": [b"#FAULT late overcurrent\n", b"#STOP\n"],
        },
        initial=[b"#ROLE rover\n"],
    )
    rc = foc.run(fake, channel=1, hold_s=0.01, current_limit=1.0, ramp=[1.0], skip_probe=True)
    assert rc == 1
    assert "S" in fake.written
    assert "I" not in fake.written


def test_foc_run_aborts_when_stop_unacknowledged(monkeypatch: pytest.MonkeyPatch) -> None:
    foc = _load_module("test_foc_nostop", "tools/foc_spin_test.py")
    monkeypatch.setattr(foc.time, "sleep", lambda _s: None)
    # Fast-forward expect() timeouts so test runs instantaneously.
    ticks = iter([0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 3.0, 10.0, 20.0])
    monkeypatch.setattr(foc.time, "monotonic", lambda: next(ticks, 100.0))
    fake = _FakeSerial(
        reply_map={"M 0": [b"#CH 0\n"], "O 1": [b"#OK\n"]},
        initial=[b"#ROLE rover\n"],
    )
    rc = foc.run(fake, channel=0, hold_s=0.01, current_limit=1.0, ramp=[1.0], skip_probe=True)
    assert rc == 1
    assert "S" in fake.written


# ---------------------------------------------------------------------------
# tools/verify_urdf_render.py
# ---------------------------------------------------------------------------

def test_verify_urdf_render_guards(tmp_path: pathlib.Path, monkeypatch: pytest.MonkeyPatch) -> None:
    urdf = _load_module("test_verify_urdf", "tools/verify_urdf_render.py")
    monkeypatch.setattr(urdf, "MESH_DIR", tmp_path)
    urdf._stl_cache.clear()

    short_hdr = tmp_path / "short.stl"
    short_hdr.write_bytes(b"too short")
    with pytest.raises(ValueError, match="header truncated"):
        urdf.load_stl("short.stl")

    short_body = tmp_path / "truncated.stl"
    short_body.write_bytes(b"\x00" * 80 + struct.pack("<I", 2) + b"\x00" * 50)
    with pytest.raises(ValueError, match="payload truncated"):
        urdf.load_stl("truncated.stl")

    with pytest.raises(ValueError, match="non-zero"):
        urdf.rot_axis((0.0, 0.0, 0.0), 0.5)

    with pytest.raises(ValueError, match="coincide"):
        urdf.render_scene([], cam_pos=(1.0, 1.0, 1.0), target=(1.0, 1.0, 1.0), width=16, height=16)

    # Empty mesh list renders cleanly to background without crashing
    img, _proj = urdf.render_scene([], cam_pos=(1.0, 0.0, 0.0), target=(0.0, 0.0, 0.0), width=16, height=12)
    assert img.shape == (12, 16, 3)


# ---------------------------------------------------------------------------
# tools/vision/calibrate_hand_eye_aruco.py
# ---------------------------------------------------------------------------

def test_hand_eye_kinematics_without_ros() -> None:
    cal = _load_module("test_cal_aruco", "tools/vision/calibrate_hand_eye_aruco.py")
    R, t = cal.wrist_pose_in_base([0.0, 0.0, 0.0, 0.0])
    assert R.shape == (3, 3)
    assert t.shape == (3, 1)
    np.testing.assert_allclose(R, np.eye(3), atol=1e-9)
    assert math.isclose(float(t[2, 0]), cal.Z0 + cal.L1 + cal.L2, abs_tol=1e-9)

    with pytest.raises(ValueError, match="4 joint angles"):
        cal.wrist_pose_in_base([0.0, 0.0, 0.0])

    # Gimbal lock at pitch = +pi/2 should still produce finite RPY
    R_gimbal = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
    r, p, y = cal.rot_to_rpy(R_gimbal)
    assert all(math.isfinite(a) for a in (r, p, y))
    assert math.isclose(p, math.pi / 2.0, abs_tol=1e-6)


# ---------------------------------------------------------------------------
# tools/rknn/convert_yolov8.py
# ---------------------------------------------------------------------------

def test_rknn_convert_arg_validation(tmp_path: pathlib.Path) -> None:
    conv = _load_module("test_convert_yolov8", "tools/rknn/convert_yolov8.py")
    onnx_file = tmp_path / "model.onnx"
    onnx_file.write_bytes(b"fake-onnx")
    out_file = tmp_path / "out.rknn"

    args = conv.parse_args(["--onnx", str(onnx_file), "--out", str(out_file), "--quant", "fp16"])
    assert args.onnx == str(onnx_file)
    assert args.quant == "fp16"

    with pytest.raises(SystemExit):
        conv.parse_args(["--onnx", str(tmp_path / "missing.onnx"), "--out", str(out_file), "--quant", "fp16"])

    with pytest.raises(SystemExit):
        conv.parse_args(
            ["--onnx", str(onnx_file), "--out", str(out_file), "--quant", "fp16", "--input-size", "300"]
        )

    with pytest.raises(SystemExit):
        conv.parse_args(["--onnx", str(onnx_file), "--out", str(out_file), "--quant", "i8"])

    bad_cfg = tmp_path / "bad_hybrid.yaml"
    bad_cfg.write_text("- not-a-mapping\n", encoding="utf-8")
    with pytest.raises(ValueError, match="mapping"):
        conv._patch_hybrid_cfg_for_yolo_heads(bad_cfg)


# ---------------------------------------------------------------------------
# tools/nlu_train/train_nlu_model.py
# ---------------------------------------------------------------------------

def test_nlu_train_dry_run_and_features() -> None:
    nlu_train = _load_module("test_train_nlu", "tools/nlu_train/train_nlu_model.py")
    nlu_train.validate_corpus()
    feats = nlu_train.extract_features("カメラを止めて")
    assert feats
    norm = math.sqrt(sum(v * v for v in feats.values()))
    assert math.isclose(norm, 1.0, abs_tol=1e-6)

    acc, q_acc = nlu_train.train(dry_run=True)
    assert acc >= 0.95
    assert q_acc >= 0.95


# ---------------------------------------------------------------------------
# scripts/compile_launch_plan.py
# ---------------------------------------------------------------------------

def test_compile_launch_plan_helpers(tmp_path: pathlib.Path) -> None:
    try:
        clp = _load_module("test_compile_launch_plan", "scripts/compile_launch_plan.py")
    except ModuleNotFoundError as exc:
        pytest.skip(f"ROS 2 Python environment not sourced: {exc}")

    assert clp._parse_bool_flag("true") is True
    assert clp._parse_bool_flag("false") is False
    assert clp._parse_bool_flag("0") is False
    assert clp._parse_bool_flag("no") is False

    spec = clp.ProcessSpec(
        cmd=["/bin/echo", "hello world"],
        shell=False,
        env=OrderedDict([("FOO", "bar baz")]),
        delay=0.0,
    )
    formatted = clp._format_proc_cmd(spec)
    assert formatted.startswith("env FOO='bar baz' ")
    assert "/bin/echo 'hello world'" in formatted

    with pytest.raises(RuntimeError, match="empty process command"):
        clp._format_proc_cmd(clp.ProcessSpec(cmd=[], shell=False, env=OrderedDict(), delay=0.0))

    procs_sh = tmp_path / "procs.sh"
    with pytest.raises(RuntimeError, match="invalid environment variable"):
        clp._write_procs_script(str(procs_sh), {"1BAD": "x"}, [], [])

    bad_delay = clp.ProcessSpec(cmd=["/bin/echo"], shell=False, env=OrderedDict(), delay=-1.0)
    with pytest.raises(RuntimeError, match="delay"):
        clp._write_procs_script(str(procs_sh), {}, [bad_delay], [])

    # Manifest round-trip check (V2 header, NODE record, END marker)
    manifest = tmp_path / "plan.manifest"
    node = clp.ComposableNodeSpec(
        package="demo_pkg",
        plugin="demo::Node",
        library="/usr/lib/libdemo.so",
        name="demo_node",
        namespace="/ns",
        use_intra_process=True,
        param_files=[],
        remappings=[("in", "/out")],
        params=OrderedDict([("flag", True), ("count", 42), ("rate", 1.5), ("label", "ok")]),
    )
    clp._write_manifest(str(manifest), [node])
    data = manifest.read_bytes()
    assert data.startswith(b"MEISTER_MANIFEST_V2\nNODE\n")
    assert data.endswith(b"END\n")
