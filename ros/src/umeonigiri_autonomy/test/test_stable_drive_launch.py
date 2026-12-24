"""新しいヘッドレス統合 launch と安定性テスト CLI の契約テスト。"""
import importlib.util
import json
import os
from pathlib import Path

from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node

PKG = Path(__file__).resolve().parents[1]
LAUNCH = PKG / "launch"


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def unwrap(value):
    """launch の TextSubstitution / tuple を人間が読める値へ戻す。"""
    while hasattr(value, "text"):
        value = value.text
    if isinstance(value, (list, tuple)):
        if len(value) == 1:
            return unwrap(value[0])
        return tuple(unwrap(item) for item in value)
    if isinstance(value, str) and "\n...\n" in value:
        return value.split("\n...\n", 1)[0]
    return value


def launch_file_name(entity):
    source = entity.__dict__["_IncludeLaunchDescription__launch_description_source"]
    return os.path.basename(str(unwrap(source.__dict__["_LaunchDescriptionSource__location"])))


def included_names(module):
    return {launch_file_name(entity)
            for entity in module.generate_launch_description().entities
            if isinstance(entity, IncludeLaunchDescription)}


def include_arguments(entity):
    raw = entity.__dict__.get("_IncludeLaunchDescription__launch_arguments", ())
    return {unwrap(key): unwrap(value) for key, value in raw}


def _make_fake_vision_share(tmp_path):
    """テスト環境に RKNN モデルが未配置でも決定的に検証できるようダミー share を作る。"""
    share = tmp_path / "umeonigiri_vision"
    (share / "models").mkdir(parents=True)
    (share / "config").mkdir(parents=True)
    (share / "models" / "yolov8n-zoo.rknn").write_bytes(b"")
    (share / "config" / "coco_labels.txt").write_text("bottle\n", encoding="utf-8")
    return str(share)


def test_stable_drive_launch_includes_headless_navigation_and_web(monkeypatch, tmp_path):
    import ament_index_python.packages as ament_packages
    fake_vision = _make_fake_vision_share(tmp_path)
    orig_get_share = ament_packages.get_package_share_directory

    def fake_get_share(pkg):
        if pkg == "umeonigiri_vision":
            return fake_vision
        return orig_get_share(pkg)

    monkeypatch.setattr(ament_packages, "get_package_share_directory", fake_get_share)
    module = load(LAUNCH / "stable_drive_vision.launch.py", "stable_drive_launch")
    entities = module.generate_launch_description().entities
    names = {launch_file_name(entity) for entity in entities
             if isinstance(entity, IncludeLaunchDescription)}
    assert {
        "robot_state_publisher.launch.py",
        "simulation.launch.py",
        "slam.launch.py",
        "navigation.launch.py",
        "umeonigiri_webnav.launch.py",
    } <= names
    include_args = {launch_file_name(entity): include_arguments(entity)
                    for entity in entities if isinstance(entity, IncludeLaunchDescription)}
    assert include_args["robot_state_publisher.launch.py"]["with_arm"] == "true"
    assert include_args["simulation.launch.py"]["with_arm"] == "true"
    nodes = [entity for entity in entities if isinstance(entity, Node)]
    assert any("yolo_grasp_node" in repr(node._Node__node_executable) for node in nodes)


def test_existing_headless_launch_is_unchanged_in_shape():
    module = load(LAUNCH / "arm_vision_slam.launch.py", "arm_vision_slam_launch")
    entities = module.generate_launch_description().entities
    names = {launch_file_name(entity) for entity in entities
             if isinstance(entity, IncludeLaunchDescription)}
    assert {"simulation.launch.py", "slam.launch.py"} <= names
    assert "navigation.launch.py" not in names
    include_args = {launch_file_name(entity): include_arguments(entity)
                    for entity in entities if isinstance(entity, IncludeLaunchDescription)}
    assert include_args["robot_state_publisher.launch.py"]["with_arm"] == "true"
    assert include_args["simulation.launch.py"]["with_arm"] == "true"
    nodes = [entity for entity in entities if isinstance(entity, Node)]
    assert all("webnav" not in repr(node) for node in nodes)
    mode_params = {}
    for node in nodes:
        params = {}
        for group in node._Node__parameters:
            for key, value in group.items():
                params[unwrap(key)] = unwrap(value)
        if "initial_mode" in params:
            mode_params = params
    assert mode_params.get("use_sim_time") is True


def test_shared_vision_node_disables_detection_gate(monkeypatch, tmp_path):
    fake_vision = _make_fake_vision_share(tmp_path)
    module = load(LAUNCH / "vision_node_common.py", "vision_node_common")
    monkeypatch.setattr(module, "get_package_share_directory", lambda _pkg: fake_vision)
    node = module.arm_vision_node()
    assert "yolo_grasp_node" in repr(node._Node__node_executable)
    parameters = {}
    for group in node._Node__parameters:
        for key, value in group.items():
            parameters[unwrap(key)] = unwrap(value)
    assert parameters["detection_fps"] == 0.0
    assert parameters["image_topic"] == "/arm_camera/image_raw"


def test_default_goals_are_normalized(monkeypatch, tmp_path):
    """既定の 2 要素 GOALS でも 3 要素として展開され走行できる。"""
    script = load(PKG / "scripts" / "stability_test.py", "stability_default")

    class Response:
        def __init__(self, payload):
            self.payload = payload

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def read(self):
            return json.dumps(self.payload).encode()

    def fake_urlopen(request, timeout=5):
        endpoint = str(getattr(request, "full_url", request)).rsplit("/", 1)[-1]
        if endpoint == "status":
            return Response({"state": "succeeded"})
        if endpoint == "pose":
            return Response({"has_pose": True, "x": 0.0, "y": 0.0})
        return Response({"ok": True})

    monkeypatch.setattr(script.urllib.request, "urlopen", fake_urlopen)
    monkeypatch.setattr(script.time, "sleep", lambda seconds: None)
    out = tmp_path / "stability.json"
    code = script.main(["--base", "http://127.0.0.1:1", "--out", str(out),
                        "--timeout", "0.1", "--post-delay", "0"])
    assert code == 0
    assert len(json.loads(out.read_text(encoding="utf-8"))) == len(script.GOALS)


def test_stability_test_writes_custom_output(monkeypatch, tmp_path):
    script = load(PKG / "scripts" / "stability_test.py", "stability_script")

    class Response:
        def __init__(self, payload):
            self.payload = payload

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def read(self):
            return json.dumps(self.payload).encode()

    def fake_urlopen(request, timeout=5):
        url = getattr(request, "full_url", request)
        endpoint = str(url).rsplit("/", 1)[-1]
        if endpoint == "status":
            return Response({"state": "succeeded"})
        if endpoint == "pose":
            return Response({"has_pose": True, "x": 1.0, "y": 2.0})
        return Response({"ok": True})

    monkeypatch.setattr(script.urllib.request, "urlopen", fake_urlopen)
    monkeypatch.setattr(script.time, "sleep", lambda seconds: None)
    out = tmp_path / "stability.json"
    goals = tmp_path / "goals.json"
    goals.write_text("[[1.0, 2.0], [1.0, 2.0]]", encoding="utf-8")
    code = script.main(["--base", "http://127.0.0.1:1", "--out", str(out),
                        "--goals", str(goals), "--timeout", "0.1", "--post-delay", "0"])
    assert code == 0
    results = json.loads(out.read_text(encoding="utf-8"))
    assert len(results) == 2
    assert all(result["state"] == "succeeded" and result["err_m"] == 0.0
               for result in results)


def test_real_robot_foc_production_forces_foc_feedback_and_respects_baud(monkeypatch):
    """foc_production forces wheel feedback and uses foc_baud without a hard-coded override."""
    import ament_index_python.packages as ament_packages
    from launch import LaunchContext
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.descriptions import ComposableNode
    from launch_ros.parameter_descriptions import ParameterValue

    shares = {
        "umeonigiri_autonomy": PKG,
        "umeonigiri_vision": PKG.parent / "umeonigiri_vision",
        "umeonigiri_moveit_config": PKG.parent / "umeonigiri_moveit_config",
    }
    monkeypatch.setattr(
        ament_packages, "get_package_share_directory",
        lambda pkg: str(shares.get(pkg, PKG)))
    module = load(LAUNCH / "real_robot.launch.py", "real_robot_launch")
    entities = module.generate_launch_description().entities

    def eval_value(value, ctx):
        if isinstance(value, ParameterValue):
            return value.evaluate(ctx)
        if hasattr(value, "perform"):
            return value.perform(ctx)
        if isinstance(value, (list, tuple)):
            return "".join(str(eval_value(v, ctx)) for v in value)
        return value

    def param_dicts(entity):
        if isinstance(entity, ComposableNodeContainer):
            descs = entity._ComposableNodeContainer__composable_node_descriptions
        elif isinstance(entity, ComposableNode):
            descs = [entity]
        else:
            return []
        out = []
        for desc in descs:
            for group in desc.parameters or []:
                if isinstance(group, dict):
                    out.append(group)
        return out

    def node_param_dicts(entity):
        if isinstance(entity, Node):
            return [group for group in entity._Node__parameters if isinstance(group, dict)]
        return []

    def collect_groups(ents):
        serial, foc = [], []
        for entity in ents:
            for group in param_dicts(entity):
                if any("use_foc_wheel_feedback" == unwrap(k) for k in group):
                    serial.append(group)
            for group in node_param_dicts(entity):
                if any("baud" == unwrap(k) for k in group):
                    foc.append(group)
        return serial, foc

    def check_launch(drive_profile, requested_feedback, requested_baud):
        ents = module.generate_launch_description().entities
        serial, foc = collect_groups(ents)
        assert serial, "serial bridge parameter group with use_foc_wheel_feedback not found"
        assert foc, "foc bridge parameter group with baud not found"
        ctx = LaunchContext()
        ctx.launch_configurations.update({
            "drive_profile": drive_profile,
            "use_foc_wheel_feedback": requested_feedback,
            "foc_baud": requested_baud,
        })
        serial_key = next(k for k in serial[0] if unwrap(k) == "use_foc_wheel_feedback")
        foc_key = next(k for k in foc[0] if unwrap(k) == "baud")
        return eval_value(serial[0][serial_key], ctx), int(eval_value(foc[0][foc_key], ctx))

    feedback, baud = check_launch("foc_production", "false", "115200")
    assert feedback is True
    assert baud == 115200
    feedback, baud = check_launch("foc_production", "false", "460800")
    assert feedback is True
    assert baud == 460800
    feedback, baud = check_launch("mainboard_only", "false", "115200")
    assert feedback is False
    assert baud == 115200


def test_real_robot_splits_into_three_affinity_containers(monkeypatch):
    """L1: RK3588 big.LITTLE 3-container split (nav_rt / io_bridge / aux_ui)."""
    import ament_index_python.packages as ament_packages
    from launch_ros.actions import ComposableNodeContainer

    shares = {
        "umeonigiri_autonomy": PKG,
        "umeonigiri_vision": PKG.parent / "umeonigiri_vision",
        "umeonigiri_moveit_config": PKG.parent / "umeonigiri_moveit_config",
    }
    monkeypatch.setattr(
        ament_packages, "get_package_share_directory",
        lambda pkg: str(shares.get(pkg, PKG)))
    module = load(LAUNCH / "real_robot.launch.py", "real_robot_launch_l1")
    entities = module.generate_launch_description().entities
    containers = [e for e in entities if isinstance(e, ComposableNodeContainer)]
    names = {unwrap(c._Node__node_name) for c in containers}
    assert {"io_bridge_container", "aux_ui_container", "nav_rt_container"} <= names
    assert "nav2_container" not in names
    by_name = {unwrap(c._Node__node_name): c for c in containers}
    io_nodes = {unwrap(d.node_name) for d in by_name["io_bridge_container"]._ComposableNodeContainer__composable_node_descriptions}
    assert {"d500_node", "umeonigiri_serial_bridge"} <= io_nodes
    aux_nodes = {unwrap(d.node_name) for d in by_name["aux_ui_container"]._ComposableNodeContainer__composable_node_descriptions}
    assert "umeonigiri_webnav_workers" in aux_nodes
    nav_nodes = {unwrap(d.node_name) for d in by_name["nav_rt_container"]._ComposableNodeContainer__composable_node_descriptions}
    assert {"controller_server", "planner_server", "bt_navigator"} <= nav_nodes
