import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def vision_launch(image_topic='/camera/image_raw', detections_topic='detections'):
    """シミュレーション用の画像認識。Gazebo カメラを読める ONNX 版だけを使う。

    NPU 版 (yolo_grasp) は /dev/video0 を直接開く実装で、Gazebo が配る
    /camera/image_raw を読めない。実機用の NPU を既定のまま選ぶと、
    シミュレーションでは PC カメラを見てしまい、モデルが無い環境では
    起動直後に落ちる。モデルは *.onnx が gitignore 対象なので、
    無い場合は落ちるノードを増やさず取得方法だけ伝える。
    """
    pkg_vision = get_package_share_directory('umeonigiri_vision')
    models = os.path.join(pkg_vision, 'models')
    for name in ('yolov8n-320.onnx', 'yolov8n.onnx'):
        model_path = os.path.join(models, name)
        if os.path.isfile(model_path):
            if detections_topic != 'detections':
                return Node(
                    package='umeonigiri_vision',
                    executable='detection_node',
                    name='arm_yolo_detector',
                    output='screen',
                    additional_env={
                        'OMP_NUM_THREADS': '2',
                        'OPENBLAS_NUM_THREADS': '2',
                    },
                    parameters=[{
                        'image_topic': image_topic,
                        'model_path': model_path,
                        'inference_threads': 2,
                        'conf_threshold': 0.45,
                        'publish_annotated': False,
                        'use_sim_time': True,
                    }],
                    remappings=[('detections', detections_topic)],
                )
            return IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_vision, 'launch', 'pc_vision.launch.py')),
                launch_arguments={
                    'backend': 'onnx',
                    'model_path': model_path,
                    'image_topic': image_topic,
                    'use_pc_camera': 'false',
                    # Cap ONNX to 2 threads so it does not contend with Gazebo CPU rendering.
                    'inference_threads': '2',
                }.items())
    return LogInfo(msg='[vision] ONNX model not found; skipping vision node.'
                       ' Download with `ros2 run umeonigiri_vision download_model`.')


def _positive_int(value, default):
    try:
        parsed = int(value)
    except (TypeError, ValueError):
        return default
    return parsed if parsed > 0 else default


def _arm_or_vision_nodes(context):
    with_arm = context.launch_configurations.get('with_arm', 'false').lower() == 'true'
    if not with_arm:
        return [vision_launch()]

    with_yolo = context.launch_configurations.get('with_yolo', 'false').lower() == 'true'
    world_key = context.launch_configurations.get('world', 'grasp_arena')
    stop_on_detect = (world_key == 'grasp_arena')
    cam_width = _positive_int(context.launch_configurations.get('arm_camera_width'), 640)
    cam_height = _positive_int(context.launch_configurations.get('arm_camera_height'), 360)
    pkg_moveit = get_package_share_directory('umeonigiri_moveit_config')
    profile_yaml = os.path.join(pkg_moveit, 'config', 'auto_grasp_mobile_sim.yaml')
    with open(profile_yaml, 'r', encoding='utf-8') as f:
        profile_cfg = yaml.safe_load(f) or {}
    grasp_cfg = (profile_cfg.get('auto_grasp_node') or {}).get('ros__parameters') or {}
    bridge_cfg = (profile_cfg.get('arm_gazebo_bridge') or {}).get('ros__parameters') or {}
    det_params = {
        'detector_mode': 'yolo_or_vision' if with_yolo else 'vision',
        'image_topic': '/arm_camera/image_raw',
        'self_mask_bottom_ratio': float(grasp_cfg.get('self_mask_bottom_ratio', 0.30)),
        'use_sim_time': True,
    }
    if cam_width < 640:
        # sim_target_detector floors its resolution scale at 1.0; preserve the 640x360
        # angular thresholds by scaling pixel area with width^2 and radius with width.
        # Widths above 640 are already scaled by the detector's res_scale.
        width_scale = cam_width / 640.0
        det_params['min_area_px'] = 180.0 * width_scale * width_scale
        det_params['overhead_roi_radius_px'] = 180.0 * width_scale
    for key in (
        'horizontal_fov_rad',
        'camera_wrist_xyz',
        'camera_wrist_rpy',
        'arm_z0_m',
        'arm_l1_m',
        'arm_l2_m',
        'arm_l3_m',
    ):
        if key in grasp_cfg:
            det_params[key] = grasp_cfg[key]
    if 'arm_mount_xyz' in bridge_cfg:
        det_params['arm_mount_xyz'] = bridge_cfg['arm_mount_xyz']
    if 'grasp_plane_z' in grasp_cfg:
        det_params['floor_z_in_arm_base'] = float(grasp_cfg['grasp_plane_z']) - 0.042

    nodes = [
        Node(
            package='umeonigiri_moveit_config',
            executable='arm_gazebo_bridge',
            name='arm_gazebo_bridge',
            output='screen',
            parameters=[profile_yaml, {'use_sim_time': True}],
        ),
        Node(
            package='umeonigiri_moveit_config',
            executable='sim_target_detector',
            name='sim_target_detector',
            output='screen',
            parameters=[det_params],
        ),
        Node(
            package='umeonigiri_moveit_config',
            executable='auto_grasp_node',
            name='auto_grasp_node',
            output='screen',
            parameters=[profile_yaml, {
                'use_sim_time': True,
                'stop_on_detect': stop_on_detect,
                # Keep the intrinsics and pixel-ratio gates in sync with the rendered image.
                'image_width': cam_width,
                'image_height': cam_height,
            }],
        ),
    ]
    if with_yolo:
        nodes.append(vision_launch(image_topic='/arm_camera/image_raw',
                                   detections_topic='/yolo/detections'))
    return nodes


def generate_launch_description():
    pkg_nav = get_package_share_directory('umeonigiri_autonomy')
    pkg_web_nav = get_package_share_directory('umeonigiri_webnav')

    declare_world_arg = DeclareLaunchArgument(
        'world', default_value='grasp_arena',
        description='World to load: grasp_arena, warehouse, maze, empty, stairs')
    declare_gui_arg = DeclareLaunchArgument('gui', default_value='true',
                                            description='Gazebo GUI を出すか (false=ヘッドレス)')
    declare_profile_arg = DeclareLaunchArgument(
        'sensor_profile', default_value='full',
        description='センサの重さ。full=360点/8Hz、lite=360点/5Hz (ソフトウェア描画向け)')
    declare_arm_arg = DeclareLaunchArgument(
        'with_arm', default_value='true',
        description='手先カメラ付き4-DOFアーム＋自動把持スタックを統合起動するか')
    declare_yolo_arg = DeclareLaunchArgument(
        'with_yolo', default_value='false',
        description='with_arm=true 時に手先カメラ用 ONNX YOLO 検出も併用するか')
    declare_arm_cam_rate_arg = DeclareLaunchArgument(
        'arm_camera_rate', default_value='10',
        description='手先カメラの Gazebo 配信レート [Hz]')
    declare_arm_cam_width_arg = DeclareLaunchArgument(
        'arm_camera_width', default_value='640',
        description='手先カメラの画像幅 [px]')
    declare_arm_cam_height_arg = DeclareLaunchArgument(
        'arm_camera_height', default_value='360',
        description='手先カメラの画像高さ [px]')

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav, 'launch', 'robot_state_publisher.launch.py')),
        launch_arguments={
            'sensor_profile': LaunchConfiguration('sensor_profile'),
            'with_arm': LaunchConfiguration('with_arm'),
            'arm_camera_rate': LaunchConfiguration('arm_camera_rate'),
            'arm_camera_width': LaunchConfiguration('arm_camera_width'),
            'arm_camera_height': LaunchConfiguration('arm_camera_height'),
            'use_gazebo': 'true',
            'attach_to_chassis': 'true',
        }.items()
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav, 'launch', 'simulation.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'with_arm': LaunchConfiguration('with_arm'),
        }.items()
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav, 'launch', 'slam.launch.py'))
    )

    # Nav2 nodes are lifecycle-managed; they start unconfigured and wait.
    # lifecycle_manager discovers them via bond_timeout=10.0.
    # No artificial delay needed — overlap is handled by lifecycle transitions.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav, 'launch', 'navigation.launch.py'))
    )

    web_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_web_nav, 'launch', 'umeonigiri_webnav.launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'world': LaunchConfiguration('world')}.items()
    )

    return LaunchDescription([
        declare_world_arg,
        declare_gui_arg,
        declare_profile_arg,
        declare_arm_arg,
        declare_yolo_arg,
        declare_arm_cam_rate_arg,
        declare_arm_cam_width_arg,
        declare_arm_cam_height_arg,
        robot_state_publisher,
        simulation,
        slam,
        navigation,
        web_nav,
        OpaqueFunction(function=_arm_or_vision_nodes),
    ])
