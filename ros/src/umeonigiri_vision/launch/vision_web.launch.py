"""Vision-only launch: PC camera -> YOLOv8n (ONNX) -> web view.

Unlike pc_vision.launch.py this starts nothing that needs Nav2, Gazebo, or the
arm, so it can run on its own against a webcam.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # The ONNX model lives outside the package on dev machines (models/ is
    # gitignored), so let the environment point at it.
    default_model = os.environ.get("MEISTER_VISION_MODEL", "")

    return LaunchDescription([
        DeclareLaunchArgument(
            "device", default_value="/dev/video0",
            description="PCカメラのデバイスパス"),
        DeclareLaunchArgument(
            "camera_fps", default_value="30.0",
            description="カメラの取得フレームレート [Hz]"),
        DeclareLaunchArgument(
            "rate", default_value="30.0",
            description="最大処理レート [Hz] (推論が追いつく上限で頭打ち)"),
        DeclareLaunchArgument(
            "inference_threads", default_value="4",
            description="ONNX 推論スレッド数"),
        DeclareLaunchArgument(
            "conf_threshold", default_value="0.25",
            description="信頼度しきい値"),
        DeclareLaunchArgument(
            "image_topic", default_value="/camera/image_raw",
            description="カメラ画像のトピック名"),
        DeclareLaunchArgument(
            "model", default_value=default_model,
            description="YOLO ONNX モデルのパス (空なら MEISTER_VISION_MODEL "
                        "またはパッケージ share/models)"),
        DeclareLaunchArgument(
            "host", default_value="0.0.0.0",
            description="Web ビューの待ち受けアドレス"),
        DeclareLaunchArgument(
            "port", default_value="8099",
            description="Web ビューのポート"),
        Node(
            package="umeonigiri_vision",
            executable="pc_camera",
            name="pc_camera",
            output="screen",
            parameters=[{
                "device": LaunchConfiguration("device"),
                "fps": LaunchConfiguration("camera_fps"),
            }],
        ),
        Node(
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
                "model_path": LaunchConfiguration("model"),
                "conf_threshold": LaunchConfiguration("conf_threshold"),
                "rate": LaunchConfiguration("rate"),
                "inference_threads": LaunchConfiguration("inference_threads"),
            }],
        ),
        Node(
            package="umeonigiri_vision",
            executable="vision_web",
            name="vision_web",
            output="screen",
            parameters=[{
                "host": LaunchConfiguration("host"),
                "port": LaunchConfiguration("port"),
            }],
        ),
    ])
