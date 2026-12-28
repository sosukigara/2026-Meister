#!/usr/bin/env python3
"""Offline compiler for Meister 2026 ROS 2 launch trees.

Walks mapping_nav.launch.py / real_robot.launch.py once without spawning
processes, evaluates all substitutions/conditions/OpaqueFunctions/xacro, and emits:
  1. A V2 length-prefixed manifest consumed directly by meister_component_container.
  2. A shell snippet launching all standalone processes (Gazebo, bridges, SLAM,
     WebUI, RViz, drivers, timers, per-process env & taskset prefixes).

Exits non-zero on unsupported launch actions so ./launch falls back cleanly.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shlex
import sys
from collections import OrderedDict
from collections.abc import Callable, Iterator, Mapping, Sequence
from typing import BinaryIO, TextIO, TypedDict

import yaml
_YAML_LOADER = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
import launch.frontend.parse_substitution as _lps
import launch.frontend.parser as _lfp
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from ament_index_python.resources import get_resource
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    PopEnvironment,
    PopLaunchConfigurations,
    PushEnvironment,
    PushLaunchConfigurations,
    ResetEnvironment,
    ResetLaunchConfigurations,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    TimerAction,
    UnsetLaunchConfiguration,
)
from launch.launch_context import LaunchContext
from launch.launch_description import LaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.utilities import evaluate_parameters, make_namespace_absolute

ParamScalar = bool | int | float | str
ParamValue = ParamScalar | list[ParamScalar]


class ComposableNodeSpec(TypedDict):
    package: str
    plugin: str
    library: str
    name: str
    namespace: str
    use_intra_process: bool
    param_files: list[str]
    remappings: list[tuple[str, str]]
    params: OrderedDict[str, ParamValue]


class ProcessSpec(TypedDict):
    cmd: list[str]
    shell: bool
    env: OrderedDict[str, str]
    delay: float


class ContainerSpec(TypedDict):
    name: str
    namespace: str
    delay: float
    prefix: list[str]
    thread_num: int | None
    param_files: list[str]
    inline_params: OrderedDict[str, ParamValue]
    nodes: list[ComposableNodeSpec]
    manifest_path: str


_ENV_NAME_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_PASSTHROUGH_ACTIONS = (
    LaunchDescription,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
    OpaqueFunction,
    SetLaunchConfiguration,
    UnsetLaunchConfiguration,
    PushLaunchConfigurations,
    PopLaunchConfigurations,
    ResetLaunchConfigurations,
    PushEnvironment,
    PopEnvironment,
    ResetEnvironment,
)

# --- Launch-frontend speedups (behaviour preserving) -------------------------
_orig_parse_substitution = _lps.parse_substitution
_parse_tree_cache: dict[str, object] = {}


def _fast_parse_substitution(value: str) -> list[object]:
    if not value or ("$" not in value and "\\" not in value):
        return [_lps.TextSubstitution(text=value)]
    if _lps._parser is None:
        _orig_parse_substitution(value)
    tree = _parse_tree_cache.get(value)
    if tree is None:
        tree = _parse_tree_cache[value] = _lps._parser.parse(value)
    return _lps.ExtractSubstitution().transform(tree)


_lps.parse_substitution = _lfp.parse_substitution = _fast_parse_substitution


def _fast_launch_arguments(
    self: LaunchDescription, conditional_inclusion: bool = False
) -> list[tuple[DeclareLaunchArgument, None]]:
    out: list[tuple[DeclareLaunchArgument, None]] = []
    seen: set[str] = set()

    def walk(entities: Sequence[LaunchDescriptionEntity], conditional: bool) -> None:
        for entity in entities:
            if isinstance(entity, DeclareLaunchArgument):
                if entity.name in seen:
                    continue
                seen.add(entity.name)
                entity._conditionally_included = conditional or (entity.condition is not None)
                out.append((entity, None))
            elif not isinstance(entity, IncludeLaunchDescription):
                walk(entity.describe_sub_entities(), False)
                for _, sub in entity.describe_conditional_sub_entities():
                    walk(sub, True)

    walk(self.entities, conditional_inclusion)
    return out


LaunchDescription.get_launch_arguments_with_include_launch_description_actions = (
    _fast_launch_arguments
)


def _eval_sub(context: LaunchContext, value: object) -> str:
    if value is None:
        return ""
    if isinstance(value, (str, int, float)):
        return str(value)
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _flatten_params(mapping: Mapping[object, object], prefix: str = "") -> Iterator[tuple[str, object]]:
    for k, v in mapping.items():
        full_key = f"{prefix}.{k}" if prefix else str(k)
        if isinstance(v, dict):
            yield from _flatten_params(v, full_key)
        else:
            yield full_key, v


def _parse_bool_flag(value: object) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    if isinstance(value, str):
        norm = value.strip().lower()
        if norm in ("true", "1", "yes", "on"):
            return True
        if norm in ("false", "0", "no", "off", ""):
            return False
    return bool(value)


_YAML_CACHE: dict[str, object] = {}
_LIB_CACHE: dict[str, dict[str, str]] = {}

# Heavy Nav2 composable nodes scheduled first (LPT) to minimize parallel tail latency.
_HEAVY_PLUGINS: dict[str, int] = {
    "nav2_controller::ControllerServer": 0,
    "nav2_planner::PlannerServer": 1,
    "nav2_bt_navigator::BtNavigator": 2,
    "nav2_amcl::AmclNode": 3,
    "nav2_velocity_smoother::VelocitySmoother": 4,
    "nav2_map_server::MapServer": 5,
    "nav2_map_server::MapSaver": 6,
    "nav2_lifecycle_manager::LifecycleManager": 7,
}


def _resolve_plugin_library(pkg: str, plugin: str) -> str:
    plugins = _LIB_CACHE.get(pkg)
    if plugins is None:
        plugins = {}
        try:
            content, base_path = get_resource("rclcpp_components", pkg)
            for line in content.splitlines():
                if ";" not in line:
                    continue
                entry, rel = line.split(";", 1)
                rel = rel.strip()
                plugins[entry.strip()] = rel if rel.startswith("/") else os.path.join(base_path, rel)
        except Exception:
            pass
        _LIB_CACHE[pkg] = plugins
    return plugins.get(plugin, "")


def _is_supported_param_value(v: object) -> bool:
    if isinstance(v, (bool, int, float, str)):
        return True
    if isinstance(v, (list, tuple)):
        return all(isinstance(x, (bool, int, float, str)) for x in v)
    return False


def _try_inline_yaml_params(
    path: str, ns: str, name: str, out_params: OrderedDict[str, ParamValue]
) -> bool:
    if not os.path.isfile(path):
        return False
    doc = _YAML_CACHE.get(path)
    if doc is None:
        try:
            with open(path, "r", encoding="utf-8") as f:
                doc = yaml.load(f, Loader=_YAML_LOADER)
        except Exception:
            doc = False
        _YAML_CACHE[path] = doc
    if not isinstance(doc, dict):
        return False

    ns_clean = (ns or "").rstrip("/")
    fqn = f"{ns_clean}/{name}" if name else ns_clean
    fqn_no_lead = fqn.lstrip("/")

    def _has_nested_ros_params(obj: object) -> bool:
        if not isinstance(obj, dict):
            return False
        if "ros__parameters" in obj:
            return True
        return any(_has_nested_ros_params(v) for v in obj.values())

    matched: list[tuple[int, int, dict[object, object]]] = []
    for idx, (sec_key, sec_val) in enumerate(doc.items()):
        if not isinstance(sec_val, dict):
            continue
        if "ros__parameters" not in sec_val:
            # Double-nested namespaces (e.g. local_costmap: { local_costmap: { ros__parameters: ... } })
            # configure child nodes spawned inside a component; keep the YAML file intact.
            if _has_nested_ros_params(sec_val):
                return False
            continue
        rp = sec_val["ros__parameters"]
        if rp is None:
            continue
        if not isinstance(rp, dict):
            return False

        key = str(sec_key)
        prio: int | None = None
        if key == "/**":
            prio = 0
        elif ns_clean and (key == f"{ns_clean}/**" or key == f"{ns_clean}/*"):
            prio = 1
        elif key == fqn or key == fqn_no_lead or (not ns_clean and name and key == name):
            prio = 2
        elif "*" in key:
            return False

        if prio is not None:
            matched.append((prio, idx, rp))

    matched.sort(key=lambda t: (t[0], t[1]))
    staged: list[tuple[str, ParamValue]] = []
    for _, _, rp in matched:
        for k, v in _flatten_params(rp):
            if not _is_supported_param_value(v):
                return False
            staged.append((k, list(v) if isinstance(v, tuple) else v))  # type: ignore[arg-type]

    for k, v in staged:
        out_params[k] = v
    return True


def _extract_additional_env(context: LaunchContext, action: object) -> OrderedDict[str, str]:
    raw_env = getattr(action, "additional_env", None)
    if not raw_env:
        return OrderedDict()
    out: OrderedDict[str, str] = OrderedDict()
    items = raw_env.items() if isinstance(raw_env, dict) else raw_env
    for k_sub, v_sub in items:
        k = _eval_sub(context, k_sub)
        v = _eval_sub(context, v_sub)
        if k and _ENV_NAME_RE.match(k):
            out[k] = v
    return out


def _extract_prefix(context: LaunchContext, action: object) -> list[str]:
    desc = getattr(action, "_ExecuteLocal__process_description", None)
    if desc is None:
        return []
    raw_prefix = getattr(desc, "prefix", None)
    if not raw_prefix:
        return []
    val = _eval_sub(context, raw_prefix).strip()
    return shlex.split(val) if val else []


def _extract_composable_node(context: LaunchContext, desc: ComposableNode) -> ComposableNodeSpec:
    pkg = _eval_sub(context, desc.package)
    plugin = _eval_sub(context, desc.node_plugin)
    if not pkg or not plugin:
        raise RuntimeError(f"composable node missing package or plugin: pkg={pkg!r} plugin={plugin!r}")
    name = _eval_sub(context, desc.node_name) if desc.node_name is not None else ""
    ns = _eval_sub(context, desc.node_namespace) if desc.node_namespace is not None else ""
    if ns:
        ns = make_namespace_absolute(ns)

    param_files: list[str] = []
    params: OrderedDict[str, ParamValue] = OrderedDict()
    if desc.parameters:
        evaluated = list(evaluate_parameters(context, desc.parameters))
        inlined: OrderedDict[str, ParamValue] = OrderedDict()
        all_inlined = True
        for entry in evaluated:
            if isinstance(entry, dict):
                for k, v in _flatten_params(entry):
                    if not _is_supported_param_value(v):
                        all_inlined = False
                        break
                    inlined[k] = list(v) if isinstance(v, tuple) else v  # type: ignore[assignment]
                if not all_inlined:
                    break
            elif str(entry):
                if not _try_inline_yaml_params(str(entry), ns, name, inlined):
                    all_inlined = False
                    break
        if all_inlined:
            params = inlined
        else:
            # Preserve exact ROS 2 overlay order: keep all YAML files in param_files so an earlier
            # file inlined into append_parameter_override() cannot shadow a later --params-file.
            for entry in evaluated:
                if isinstance(entry, dict):
                    for k, v in _flatten_params(entry):
                        params[k] = list(v) if isinstance(v, tuple) else v  # type: ignore[assignment]
                elif str(entry):
                    param_files.append(str(entry))

    remappings = [
        (_eval_sub(context, src), _eval_sub(context, dst))
        for src, dst in (desc.remappings or ())
    ]
    use_intra = bool(
        desc.extra_arguments
        and any(
            isinstance(e, dict) and _parse_bool_flag(e.get("use_intra_process_comms", False))
            for e in evaluate_parameters(context, desc.extra_arguments)
        )
    )
    return {
        "package": pkg,
        "plugin": plugin,
        "library": _resolve_plugin_library(pkg, plugin),
        "name": name,
        "namespace": ns,
        "use_intra_process": use_intra,
        "param_files": param_files,
        "remappings": remappings,
        "params": params,
    }


def _resolve_ros2_run_cmd(cmd: list[str]) -> list[str]:
    if len(cmd) >= 4 and cmd[0] == "ros2" and cmd[1] == "run":
        pkg, exe = cmd[2], cmd[3]
        try:
            cand = os.path.join(get_package_prefix(pkg), "lib", pkg, exe)
            if os.path.isfile(cand) and os.access(cand, os.X_OK):
                return [cand] + cmd[4:]
        except Exception:
            pass
    return cmd


def _write_cached_tmp_file(prefix: str, ext: str, content: str) -> str:
    digest = hashlib.sha1(content.encode("utf-8")).hexdigest()[:16]
    path = f"/tmp/meister_{prefix}_{digest}.{ext}"
    if not os.path.isfile(path):
        _atomic_write_text(path, lambda out: out.write(content))
    return path


def _extract_node_spec(
    context: LaunchContext,
    node_action: Node,
    delay_s: float,
    captured_urdf: list[str],
) -> ProcessSpec:
    pkg = _eval_sub(context, getattr(node_action, "node_package", getattr(node_action, "_Node__package", None)))
    exe = _eval_sub(context, getattr(node_action, "node_executable", getattr(node_action, "_Node__node_executable", None)))
    if not pkg or not exe:
        raise RuntimeError(f"node action missing package or executable: pkg={pkg!r} exe={exe!r}")
    binary = os.path.join(get_package_prefix(pkg), "lib", pkg, exe)
    if not (os.path.isfile(binary) and os.access(binary, os.X_OK)):
        raise RuntimeError(f"executable not found: {binary}")

    cmd = _extract_prefix(context, node_action) + [binary] + [
        _eval_sub(context, a) for a in (getattr(node_action, "_Node__arguments", None) or ())
    ]
    ros_args: list[str] = []
    for attr, flag in (("_Node__node_name", "__node"), ("_Node__node_namespace", "__ns")):
        raw = getattr(node_action, attr, None)
        val = _eval_sub(context, raw) if raw else ""
        if val:
            ros_args += ["-r", f"{flag}:={val}"]

    raw_params = getattr(node_action, "_Node__parameters", None)
    if raw_params:
        for entry in evaluate_parameters(context, raw_params):
            if isinstance(entry, dict):
                large_params: dict[str, object] = {}
                for k, v in _flatten_params(entry):
                    if k == "robot_description" and isinstance(v, str) and v.strip():
                        urdf_path = _write_cached_tmp_file("robot", "urdf", v)
                        if not captured_urdf:
                            captured_urdf.append(urdf_path)
                    if isinstance(v, str) and len(v) > 4096:
                        large_params[k] = v
                        continue
                    if isinstance(v, (bool, str, list, tuple)):
                        val = json.dumps(list(v) if isinstance(v, tuple) else v)
                    else:
                        val = str(v)
                    ros_args += ["-p", f"{k}:={val}"]
                if large_params:
                    yaml_body = yaml.safe_dump(
                        {"/**": {"ros__parameters": large_params}},
                        sort_keys=False,
                        allow_unicode=True,
                    )
                    pfile = _write_cached_tmp_file("param", "yaml", yaml_body)
                    ros_args += ["--params-file", pfile]
            elif str(entry):
                ros_args += ["--params-file", str(entry)]

    for src, dst in (getattr(node_action, "_Node__remappings", None) or ()):
        ros_args += ["-r", f"{_eval_sub(context, src)}:={_eval_sub(context, dst)}"]
    if ros_args:
        cmd += ["--ros-args"] + ros_args

    return {
        "cmd": cmd,
        "shell": False,
        "env": _extract_additional_env(context, node_action),
        "delay": delay_s,
    }


def _is_gz_sim_process(spec: ProcessSpec) -> bool:
    cmd = spec["cmd"]
    if spec["shell"]:
        return any("gz sim" in part for part in cmd)
    for i, part in enumerate(cmd):
        if os.path.basename(part) == "gz" and i + 1 < len(cmd) and cmd[i + 1] == "sim":
            return True
    return any("gz sim" in part for part in cmd)


def _inject_gz_fast_start(spec: ProcessSpec) -> None:
    if os.environ.get("MEISTER_GZ_FAST_START", "1") == "0":
        return
    if not _is_gz_sim_process(spec):
        return
    so = os.environ.get("MEISTER_GZ_FAST_START_SO", "")
    if not so or not os.path.isfile(so):
        return
    env = spec["env"]
    existing = env.get("LD_PRELOAD", "")
    if not existing:
        env["LD_PRELOAD"] = so
    elif so not in existing.split(":"):
        env["LD_PRELOAD"] = f"{so}:{existing}"


def _extract_exec_spec(context: LaunchContext, exec_action: ExecuteProcess, delay_s: float) -> ProcessSpec:
    parts = [_eval_sub(context, p) for p in exec_action.cmd]
    shell = bool(getattr(exec_action, "shell", False))
    prefix = _extract_prefix(context, exec_action)
    if not shell:
        parts = prefix + _resolve_ros2_run_cmd(parts)
    elif prefix:
        parts = [" ".join(shlex.quote(x) for x in prefix)] + parts
    spec: ProcessSpec = {
        "cmd": parts,
        "shell": shell,
        "env": _extract_additional_env(context, exec_action),
        "delay": delay_s,
    }
    _inject_gz_fast_start(spec)
    return spec


def _write_len_str(out: BinaryIO, s: str) -> None:
    b = s.encode("utf-8")
    out.write(f"{len(b)} ".encode("ascii") + b + b"\n")


def _write_param(out: BinaryIO, k: str, v: object) -> None:
    if isinstance(v, bool):
        out.write(b"PBOOL\n")
        _write_len_str(out, k)
        out.write(b"1\n" if v else b"0\n")
    elif isinstance(v, int):
        out.write(b"PINT\n")
        _write_len_str(out, k)
        out.write(f"{v}\n".encode("ascii"))
    elif isinstance(v, float):
        out.write(b"PDOUBLE\n")
        _write_len_str(out, k)
        out.write(f"{v!r}\n".encode("ascii"))
    elif isinstance(v, list):
        if not v:
            out.write(b"PSTR_ARR\n")
            _write_len_str(out, k)
            out.write(b"0\n")
        elif all(isinstance(x, bool) for x in v):
            out.write(b"PBOOL_ARR\n")
            _write_len_str(out, k)
            out.write(f"{len(v)}\n".encode("ascii"))
            out.writelines(b"1\n" if x else b"0\n" for x in v)
        elif all(isinstance(x, int) and not isinstance(x, bool) for x in v):
            out.write(b"PINT_ARR\n")
            _write_len_str(out, k)
            out.write(f"{len(v)}\n".encode("ascii"))
            out.writelines(f"{x}\n".encode("ascii") for x in v)
        elif all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v):
            out.write(b"PDOUBLE_ARR\n")
            _write_len_str(out, k)
            out.write(f"{len(v)}\n".encode("ascii"))
            out.writelines(f"{float(x)!r}\n".encode("ascii") for x in v)
        else:
            out.write(b"PSTR_ARR\n")
            _write_len_str(out, k)
            out.write(f"{len(v)}\n".encode("ascii"))
            for x in v:
                _write_len_str(out, str(x))
    else:
        out.write(b"PSTR\n")
        _write_len_str(out, k)
        _write_len_str(out, v if isinstance(v, str) else str(v))


def _atomic_write_bytes(path: str, write_fn: Callable[[BinaryIO], None]) -> None:
    tmp = f"{path}.{os.getpid()}.tmp"
    try:
        with open(tmp, "wb") as out:
            write_fn(out)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _atomic_write_text(path: str, write_fn: Callable[[TextIO], None]) -> None:
    tmp = f"{path}.{os.getpid()}.tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as out:
            write_fn(out)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _write_manifest(path: str, composable_nodes: Sequence[ComposableNodeSpec]) -> None:
    ordered = sorted(
        enumerate(composable_nodes),
        key=lambda item: (_HEAVY_PLUGINS.get(item[1]["plugin"], 100), item[0]),
    )

    def _emit(out: BinaryIO) -> None:
        out.write(b"MEISTER_MANIFEST_V2\n")
        for _, n in ordered:
            out.write(b"NODE\n")
            _write_len_str(out, n["package"])
            _write_len_str(out, n["plugin"])
            _write_len_str(out, n["library"])
            _write_len_str(out, n["name"])
            _write_len_str(out, n["namespace"])
            out.write(b"1\n" if n["use_intra_process"] else b"0\n")
            for pf in n["param_files"]:
                out.write(b"PFILE\n")
                _write_len_str(out, pf)
            for src, dst in n["remappings"]:
                out.write(b"REMAP\n")
                _write_len_str(out, src)
                _write_len_str(out, dst)
            for k, v in n["params"].items():
                _write_param(out, k, v)
        out.write(b"END\n")

    _atomic_write_bytes(path, _emit)


def _format_proc_cmd(spec: ProcessSpec) -> str:
    if not spec["cmd"]:
        raise RuntimeError("empty process command in launch plan")
    env_prefix = " ".join(f"{k}={shlex.quote(v)}" for k, v in spec["env"].items())
    if spec["shell"]:
        body = " ".join(spec["cmd"])
        if env_prefix:
            return f"env {env_prefix} sh -c {shlex.quote(body)}"
        return f"sh -c {shlex.quote(body)}"
    cmd_str = " ".join(shlex.quote(c) for c in spec["cmd"])
    # Prefix with 'env' so delayed "( sleep N; exec <cmd_line> )" remains valid bash syntax.
    return f"env {env_prefix} {cmd_str}" if env_prefix else cmd_str


def _build_container_ros_args(cont: ContainerSpec) -> list[str]:
    args: list[str] = []
    if cont["param_files"] or cont["inline_params"]:
        args.append("--ros-args")
        for pf in cont["param_files"]:
            args.extend(["--params-file", pf])
        for k, v in cont["inline_params"].items():
            if isinstance(v, bool):
                v_str = "true" if v else "false"
            elif isinstance(v, (list, tuple)):
                v_str = "[" + ",".join(
                    ("true" if x else "false") if isinstance(x, bool) else str(x)
                    for x in v
                ) + "]"
            else:
                v_str = str(v)
            args.extend(["-p", f"{k}:={v_str}"])
    return args


def _rewrite_gz_spawn_urdf(processes: list[ProcessSpec], urdf_path: str) -> None:
    """Replace `ros_gz_sim create -topic /robot_description` with `-file <urdf>` to skip DDS wait."""
    for spec in processes:
        if spec["shell"]:
            continue
        cmd = spec["cmd"]
        if not any(os.path.basename(part) == "create" and "ros_gz_sim" in part for part in cmd):
            continue
        for i in range(len(cmd) - 1):
            if cmd[i] == "-topic" and cmd[i + 1] in ("/robot_description", "robot_description"):
                cmd[i] = "-file"
                cmd[i + 1] = urdf_path
                break


def _write_procs_script(
    path: str,
    env_vars: Mapping[str, str],
    processes: Sequence[ProcessSpec],
    containers: Sequence[ContainerSpec],
) -> None:
    lines = ["# Auto-generated by compile_launch_plan.py; sourced by ./launch"]
    for k, v in env_vars.items():
        if not _ENV_NAME_RE.match(k):
            raise RuntimeError(f"invalid environment variable name: {k!r}")
        lines.append(f"export {k}={shlex.quote(v)}")
    lines.append("EXTRA_PIDS=()")
    for spec in processes:
        cmd_line = _format_proc_cmd(spec)
        delay = spec["delay"]
        if not math.isfinite(delay) or delay < 0.0:
            raise RuntimeError(f"invalid process delay: {delay!r}")
        if delay > 0.0:
            lines.append(f"( sleep {delay:g}; exec {cmd_line} ) &")
        else:
            lines.append(f"{cmd_line} &")
        lines.append("EXTRA_PIDS+=($!)")
    lines.append("CONTAINER_PIDS=()")
    lines.append(
        "CONTAINER_MANIFESTS=("
        + " ".join(shlex.quote(c["manifest_path"]) for c in containers)
        + ")"
    )
    for cont in containers:
        delay = cont["delay"]
        if not math.isfinite(delay) or delay < 0.0:
            raise RuntimeError(f"invalid container delay: {delay!r}")
        parts = [shlex.quote(x) for x in cont["prefix"]]
        parts.append('"$FAST_CONTAINER"')
        parts.extend(["--manifest", shlex.quote(cont["manifest_path"])])
        if cont["thread_num"] is not None and cont["thread_num"] > 0:
            parts.extend(["--threads", str(cont["thread_num"])])
        for arg in _build_container_ros_args(cont):
            parts.append(shlex.quote(arg))
        cmd_line = " ".join(parts)
        if delay > 0.0:
            lines.append(f"( sleep {delay:g}; exec {cmd_line} ) &")
        else:
            lines.append(f"{cmd_line} &")
        lines.append("CONTAINER_PIDS+=($!)")
    payload = "\n".join(lines) + "\n"
    _atomic_write_text(path, lambda out: out.write(payload))


def main() -> None:
    if len(sys.argv) < 5:
        print(
            "Usage: compile_launch_plan.py <pkg> <launch_file> <manifest_out> <procs_out> [k:=v ...]",
            file=sys.stderr,
        )
        sys.exit(2)

    package_name, file_name, manifest_out, procs_out = sys.argv[1:5]
    extra = sys.argv[5:]
    parsed: OrderedDict[str, str] = OrderedDict()
    for arg in extra:
        if ":=" not in arg:
            raise SystemExit(f"invalid launch argument (expected k:=v): {arg!r}")
        k, v = arg.split(":=", maxsplit=1)
        parsed[k] = v

    context = LaunchContext(argv=extra)
    root_ld = LaunchDescription([
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(get_package_share_directory(package_name), "launch", file_name)
            ),
            launch_arguments=parsed.items(),
        )
    ])

    containers: list[ContainerSpec] = []
    container_by_obj: dict[int, ContainerSpec] = {}
    processes: list[ProcessSpec] = []
    env_vars: OrderedDict[str, str] = OrderedDict()
    captured_urdf: list[str] = []

    def _find_or_create_container(
        entity: ComposableNodeContainer, delay_s: float
    ) -> ContainerSpec:
        raw_name = getattr(entity, "_Node__node_name", None)
        raw_ns = getattr(entity, "_Node__node_namespace", None)
        cname = _eval_sub(context, raw_name) if raw_name else ""
        cns = _eval_sub(context, raw_ns) if raw_ns else ""
        pfx = _extract_prefix(context, entity)
        for existing in containers:
            if (
                existing["name"] == cname
                and existing["namespace"] == cns
                and abs(existing["delay"] - delay_s) <= 1e-6
                and existing["prefix"] == pfx
            ):
                container_by_obj[id(entity)] = existing
                return existing
        spec: ContainerSpec = {
            "name": cname,
            "namespace": cns,
            "delay": delay_s,
            "prefix": pfx,
            "thread_num": None,
            "param_files": [],
            "inline_params": OrderedDict(),
            "nodes": [],
            "manifest_path": "",
        }
        containers.append(spec)
        container_by_obj[id(entity)] = spec
        return spec

    def _resolve_target_container(entity: LoadComposableNodes) -> ContainerSpec:
        raw_target = getattr(
            entity,
            "target_container",
            getattr(entity, "_LoadComposableNodes__target_container", None),
        )
        if raw_target is not None and id(raw_target) in container_by_obj:
            return container_by_obj[id(raw_target)]
        target_name = ""
        if isinstance(raw_target, ComposableNodeContainer):
            rn = getattr(raw_target, "_Node__node_name", None)
            target_name = _eval_sub(context, rn) if rn else ""
        elif raw_target is not None:
            target_name = _eval_sub(context, raw_target)
        target_clean = target_name.lstrip("/")
        if target_clean:
            for c in containers:
                c_fqn = f"{c['namespace'].strip('/')}/{c['name']}".lstrip("/")
                if c["name"] == target_clean or c_fqn == target_clean:
                    return c
        if containers:
            return containers[0]
        # Fallback synthetic container when LoadComposableNodes appears before any container.
        spec: ContainerSpec = {
            "name": target_clean or "component_container",
            "namespace": "",
            "delay": 0.0,
            "prefix": [],
            "thread_num": None,
            "param_files": [],
            "inline_params": OrderedDict(),
            "nodes": [],
            "manifest_path": "",
        }
        containers.append(spec)
        return spec

    def walk(entity: LaunchDescriptionEntity | None, delay_s: float = 0.0) -> None:
        if entity is None:
            return
        cond = getattr(entity, "condition", None)
        if cond is not None and not cond.evaluate(context):
            return

        if isinstance(entity, LogInfo):
            return

        if isinstance(entity, TimerAction):
            period_val = float(_eval_sub(context, entity.period))
            if not math.isfinite(period_val) or period_val < 0.0:
                raise RuntimeError(f"invalid TimerAction period: {period_val!r}")
            for sub in (entity.actions or ()):
                walk(sub, delay_s + period_val)
            return

        if isinstance(entity, (ComposableNodeContainer, LoadComposableNodes)):
            if isinstance(entity, ComposableNodeContainer):
                cont = _find_or_create_container(entity, delay_s)
                raw_cparams = getattr(
                    entity,
                    "parameters",
                    getattr(entity, "_Node__parameters", None),
                )
                if raw_cparams:
                    for entry in evaluate_parameters(context, raw_cparams):
                        if isinstance(entry, dict):
                            for k, v in _flatten_params(entry):
                                if k == "thread_num":
                                    try:
                                        cont["thread_num"] = int(v)  # type: ignore[arg-type]
                                    except (TypeError, ValueError):
                                        pass
                                    continue
                                cont["inline_params"][k] = (
                                    list(v) if isinstance(v, tuple) else v  # type: ignore[assignment]
                                )
                        elif str(entry):
                            pf = str(entry)
                            if pf not in cont["param_files"]:
                                cont["param_files"].append(pf)
            else:
                cont = _resolve_target_container(entity)
            cls_name = type(entity).__name__
            descs = getattr(
                entity,
                "composable_node_descriptions",
                getattr(entity, f"_{cls_name}__composable_node_descriptions", ()),
            )
            for d in descs:
                d_cond = d.condition()
                if d_cond is None or d_cond.evaluate(context):
                    cont["nodes"].append(_extract_composable_node(context, d))
            return

        if isinstance(entity, Node):
            processes.append(_extract_node_spec(context, entity, delay_s, captured_urdf))
            return

        if isinstance(entity, ExecuteProcess):
            processes.append(_extract_exec_spec(context, entity, delay_s))
            return

        if isinstance(entity, SetEnvironmentVariable):
            env_name = _eval_sub(context, entity.name)
            if not _ENV_NAME_RE.match(env_name):
                raise RuntimeError(f"invalid environment variable name: {env_name!r}")
            env_vars[env_name] = _eval_sub(context, entity.value)
            entity.visit(context)
            return

        if not isinstance(entity, _PASSTHROUGH_ACTIONS):
            raise RuntimeError(f"unsupported launch action: {type(entity).__name__}")

        for sub in (entity.visit(context) or ()):
            walk(sub, delay_s)

    walk(root_ld, 0.0)
    active_containers = [c for c in containers if c["nodes"]]
    if not active_containers:
        raise RuntimeError("no composable nodes discovered in launch tree")

    if captured_urdf:
        _rewrite_gz_spawn_urdf(processes, captured_urdf[0])

    # Remove stale numbered manifests from prior runs with more containers.
    for old_idx in range(len(active_containers), 16):
        old_path = f"{manifest_out}.{old_idx}"
        if os.path.exists(old_path):
            try:
                os.unlink(old_path)
            except OSError:
                pass

    for idx, cont in enumerate(active_containers):
        mpath = manifest_out if idx == 0 else f"{manifest_out}.{idx}"
        cont["manifest_path"] = mpath
        _write_manifest(mpath, cont["nodes"])

    _write_procs_script(procs_out, env_vars, processes, active_containers)


if __name__ == "__main__":
    main()
