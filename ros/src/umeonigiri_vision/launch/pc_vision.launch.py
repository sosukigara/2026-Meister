"""Launch file for vision detection with NPU (RKNN) or ONNX backend."""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch import conditions
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def default_rknn_model(share):
    candidates = (
        "yolo11m-hybrid-zoo.rknn",
        "yolo11m-zoo.rknn",
        "yolo11l-832x480-hybrid-zoo.rknn",
        "yolo11l-832x480-zoo.rknn",
        "yolo11l-zoo.rknn",
        "yolo11s-640x384-zoo.rknn",
        "yolo11s-zoo.rknn",
        "yolov8m-zoo.rknn",
        "yolov8s-zoo.rknn",
        "yolov8n-640x384-zoo.rknn",
        "yolov8n-zoo.rknn",
    )
    for name in candidates:
        path = os.path.join(share, "models", name)
        if os.path.isfile(path):
            return path
    return os.path.join(share, "models", "yolo11s-zoo.rknn")


def _default_onnx_candidates(share):
    candidates = [
        os.path.join(share, "models", "yolov8n-320.onnx"),
        os.path.join(share, "models", "yolov8n.onnx"),
    ]
    try:
        prefix = get_package_prefix("umeonigiri_vision")
        ws = os.path.dirname(os.path.dirname(prefix))
        candidates.append(
            os.path.join(ws, "src", "umeonigiri_vision", "models", "yolov8n.onnx"))
    except Exception:
        pass
    return candidates


def _onnx_model_search(context, share):
    explicit = LaunchConfiguration("model_path").perform(context).strip()
    if explicit:
        return (explicit if os.path.isfile(explicit) else ""), [explicit]
    tried = []
    env_path = os.environ.get("MEISTER_VISION_MODEL", "")
    if env_path:
        tried.append(env_path)
        if os.path.isfile(env_path):
            return env_path, tried
    tried.extend(_default_onnx_candidates(share))
    for path in tried:
        if os.path.isfile(path):
            return path, tried
    return "", tried


def _build_onnx_nodes(context):
    backend = LaunchConfiguration("backend").perform(context)
    if backend not in ("npu", "onnx"):
        raise RuntimeError(
            f"Unsupported backend='{backend}'. Expected 'npu' or 'onnx'.")
    if backend != "onnx":
        return []
    share = get_package_share_directory("umeonigiri_vision")
    nodes = []
    # Keep /camera/image_raw alive even without a model: the Web UI can still preview the
    # camera, and pc_camera now backs off logging when /dev/video0 is absent.
    if LaunchConfiguration("use_pc_camera").perform(context).lower() == "true":
        nodes.append(Node(
            package="umeonigiri_vision",
            executable="pc_camera",
            name="pc_camera",
            output="screen",
            parameters=[{
                "device": LaunchConfiguration("device"),
                "width": LaunchConfiguration("camera_width"),
                "height": LaunchConfiguration("camera_height"),
                "fps": LaunchConfiguration("camera_fps"),
            }],
        ))
    model, tried = _onnx_model_search(context, share)
    if not model:
        tried_lines = "\n  - ".join(tried) if tried else "(none)"
        nodes.append(LogInfo(msg=(
            "[vision] ONNX model not found; skipping detection_node."
            " Download with `ros2 run umeonigiri_vision download_model.py` or pass model_path.\n"
            f"  Searched paths:\n  - {tried_lines}")))
        return nodes
    nodes.append(Node(
        package="umeonigiri_vision",
        executable="detection_node",
        name="umeonigiri_vision",
        output="screen",
        additional_env={
            "OMP_NUM_THREADS": "2",
            "OPENBLAS_NUM_THREADS": "2",
        },
        parameters=[{
            "image_topic": LaunchConfiguration("image_topic"),
            "coord_width": LaunchConfiguration("coord_width"),
            "coord_height": LaunchConfiguration("coord_height"),
            "model_path": model,
            "conf_threshold": LaunchConfiguration("conf_threshold"),
            "iou_threshold": LaunchConfiguration("iou_threshold"),
            "rate": LaunchConfiguration("rate"),
            "inference_threads": LaunchConfiguration("inference_threads"),
            "target_class": LaunchConfiguration("target_class"),
            "target_lock_radius": LaunchConfiguration("target_lock_radius"),
        }],
    ))
    return nodes


def generate_launch_description():
    share = get_package_share_directory("umeonigiri_vision")
    labels = os.path.join(share, "config", "coco_labels.txt")
    on_npu = conditions.IfCondition(
        EqualsSubstitution(LaunchConfiguration("backend"), "npu"))

    return LaunchDescription([
        DeclareLaunchArgument(
            "device", default_value="/dev/video0",
            description="PCカメラのデバイスパス"),
        DeclareLaunchArgument(
            "camera_fps", default_value="30.0",
            description="PCカメラの配信フレームレート [Hz]"),
        DeclareLaunchArgument(
            "camera_width", default_value="1280",
            description="カメラキャプチャ幅 [px] (1280x720実画素→3コアタイル推論、出力座標はcoord_widthへ正規化)"),
        DeclareLaunchArgument(
            "camera_height", default_value="720",
            description="カメラキャプチャ高さ [px] (1280x720実画素→3コアタイル推論、出力座標はcoord_heightへ正規化)"),
        DeclareLaunchArgument(
            "coord_width", default_value="640",
            description="/detections 出力座標系の幅 [px] (auto_grasp_real.yaml 内部パラメータと一致)"),
        DeclareLaunchArgument(
            "coord_height", default_value="360",
            description="/detections 出力座標系の高さ [px] (auto_grasp_real.yaml 内部パラメータと一致)"),
        DeclareLaunchArgument(
            "image_topic", default_value="/camera/image_raw",
            description="検出ノードが購読する画像トピック名"),
        DeclareLaunchArgument(
            "conf_threshold", default_value="0.35",
            description="信頼度しきい値（ByteTrack Stage-1/2 と併用）"),
        DeclareLaunchArgument(
            "iou_threshold", default_value="0.45",
            description="NMS の IoU しきい値"),
        DeclareLaunchArgument(
            "rate", default_value="30.0",
            description="最大処理レート [Hz] (推論が追いつく上限で頭打ち)"),
        DeclareLaunchArgument(
            "inference_threads", default_value="4",
            description="ONNX 推論スレッド数 (backend:=onnx のときだけ使う)"),
        DeclareLaunchArgument(
            "target_class", default_value="-1",
            description="追跡するクラス ID (-1 は指定なし)"),
        DeclareLaunchArgument(
            "target_lock_radius", default_value="120.0",
            description="同一対象とみなす移動量 [px]"),
        DeclareLaunchArgument(
            "use_pc_camera", default_value="false",
            description="PC内蔵カメラを使うか (ONNX時のみ pc_camera ノードを起動)"),
        DeclareLaunchArgument(
            "model_path", default_value="",
            description="YOLOモデルへの明示パス。空なら自動解決"),
        DeclareLaunchArgument(
            "backend", default_value="npu",
            description="推論の実行先。npu=RKNN(この機体のNPU)、onnx=ONNX Runtime(CPU)"),
        DeclareLaunchArgument(
            "rknn_model",
            default_value=default_rknn_model(share),
            description="RKNN モデルのパス（yolo11m/yolov8m/yolo11s/yolov8s/yolov8n の順で探索）"),
        DeclareLaunchArgument(
            "display_fps", default_value="15.0",
            description="npu 時の配信レート上限 [Hz] (30Hz カメラ 2:1 同期)"),
        DeclareLaunchArgument(
            "output_fps", default_value="15.0",
            description="npu の /detections 固定配信レート [Hz] (display_fps と 1:1 同期・30Hz カメラ 2:1)。0 はカメラ同期"),
        DeclareLaunchArgument(
            "annotated_width", default_value="320",
            description="表示用画像の幅 [px]。0 で元解像度"),
        DeclareLaunchArgument(
            "npu_workers", default_value="3",
            description="RK3588 NPU 並列ワーカー数 (1..3, CORE_0/1/2 へ割当)"),
        DeclareLaunchArgument(
            "opencv_threads", default_value="2",
            description="OpenCV 内部スレッド上限（Nav2/SLAM とのコア競合防止）"),
        DeclareLaunchArgument(
            "tracker_enabled", default_value="true",
            description="軽量マルチ物体トラッカ（単発FP除去・ID維持）を有効化"),
        DeclareLaunchArgument(
            "tracker_min_hits", default_value="2",
            description="トラッカ確定までの連続フレーム数"),
        DeclareLaunchArgument(
            "tracker_max_missed", default_value="4",
            description="トラッカ見失い許容フレーム数（2相交互ズーム間の維持を含む）"),
        DeclareLaunchArgument(
            "use_topic_input", default_value="false",
            description="npu 時に V4L2 ではなく image_topic から画像を受信するか"),
        DeclareLaunchArgument(
            "class_agnostic_grasp_fallback", default_value="true",
            description="YOLO 未検出時に中央 ROI 輪郭/FastSAM フォールバックを有効化"),
        DeclareLaunchArgument(
            "fastsam_model", default_value="",
            description="FastSAM RKNN モデルのパス (空で無効)"),
        DeclareLaunchArgument(
            "roi_zoom_ratio", default_value="1.0",
            description="中央ROIズーム比 (1.0=全体, 0.35..1.0 で小物体接近時に中央を高解像度推論)"),
        DeclareLaunchArgument(
            "camera_dynamic_fps", default_value="false",
            description="V4L2 動的FPS低下を許可するか (false=モーションブラー防止・30fps固定)"),
        DeclareLaunchArgument(
            "camera_power_line_hz", default_value="50",
            description="V4L2 蛍光灯フリッカー防止 (50=東日本, 60=西日本, 0=無効)"),
        DeclareLaunchArgument(
            "camera_exposure", default_value="-1",
            description="V4L2 手動露出時間 (-1=自動, >=1 で手動固定)"),
        DeclareLaunchArgument(
            "camera_wb_temp", default_value="-1",
            description="V4L2 手動ホワイトバランス色温度 [K] (-1=自動, 2800..6500 で固定)"),
        DeclareLaunchArgument(
            "camera_backlight_comp", default_value="-1",
            description="V4L2 逆光補正 (-1=カメラ初期値, 0..160 で指定)"),
        DeclareLaunchArgument(
            "node_prefix", default_value="",
            description="yolo_grasp_node に適用する起動プレフィックス (例: taskset -c 4-7)"),
        OpaqueFunction(function=_build_onnx_nodes),

        Node(
            package="umeonigiri_vision",
            executable="yolo_grasp_node",
            name="yolo_grasp",
            prefix=LaunchConfiguration("node_prefix"),
            output="screen",
            additional_env={
                "OMP_NUM_THREADS": "2",
                "OPENBLAS_NUM_THREADS": "2",
            },
            parameters=[{
                "model": LaunchConfiguration("rknn_model"),
                "labels": labels,
                "device": LaunchConfiguration("device"),
                "capture_width": LaunchConfiguration("camera_width"),
                "capture_height": LaunchConfiguration("camera_height"),
                "coord_width": LaunchConfiguration("coord_width"),
                "coord_height": LaunchConfiguration("coord_height"),
                "conf": LaunchConfiguration("conf_threshold"),
                "iou": LaunchConfiguration("iou_threshold"),
                "display_fps": LaunchConfiguration("display_fps"),
                "output_fps": LaunchConfiguration("output_fps"),
                "annotated_width": LaunchConfiguration("annotated_width"),
                "npu_workers": LaunchConfiguration("npu_workers"),
                "opencv_threads": LaunchConfiguration("opencv_threads"),
                "tracker_enabled": LaunchConfiguration("tracker_enabled"),
                "tracker_min_hits": LaunchConfiguration("tracker_min_hits"),
                "tracker_max_missed": LaunchConfiguration("tracker_max_missed"),
                "image_topic": LaunchConfiguration("image_topic"),
                "use_topic_input": LaunchConfiguration("use_topic_input"),
                "class_agnostic_grasp_fallback": LaunchConfiguration("class_agnostic_grasp_fallback"),
                "fastsam_model": LaunchConfiguration("fastsam_model"),
                "roi_zoom_ratio": LaunchConfiguration("roi_zoom_ratio"),
                "camera_dynamic_fps": LaunchConfiguration("camera_dynamic_fps"),
                "camera_power_line_hz": LaunchConfiguration("camera_power_line_hz"),
                "camera_exposure": LaunchConfiguration("camera_exposure"),
                "camera_wb_temp": LaunchConfiguration("camera_wb_temp"),
                "camera_backlight_comp": LaunchConfiguration("camera_backlight_comp"),
            }],
            condition=on_npu,
        ),
    ])
