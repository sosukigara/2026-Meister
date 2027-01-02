import os
import platform
from launch import LaunchDescription
from launch.actions import (
    TimerAction, LogInfo, DeclareLaunchArgument,
    IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node, LifecycleNode
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def _default_real_map_yaml(pkg_share):
    """Prefer the newest saved map, else the built-in map, for map_server's initial configure."""
    candidates = []
    maps_dir = os.environ.get(
        'MEISTER_MAPS_DIR',
        os.path.join(os.path.expanduser('~'), '.local', 'share', 'meister', 'maps'))
    for directory in (maps_dir, os.path.join(pkg_share, 'maps')):
        if not os.path.isdir(directory):
            continue
        for name in os.listdir(directory):
            if name.endswith('.yaml'):
                path = os.path.join(directory, name)
                if os.path.isfile(path):
                    candidates.append(path)
    if candidates:
        return max(candidates, key=os.path.getmtime)
    return ''


def _default_rknn_model(pkg_vision):
    candidates = (
        # Hybrid FP16-head YOLO11m runs ~22.6 Hz on 2 NPU workers (Core 2 left free for FastSAM_S)
        # with +44-54% more detections and stronger small-object recall than yolo11s-640x384.
        'yolo11m-hybrid-zoo.rknn',
        'yolo11m-zoo.rknn',
        'yolo11l-832x480-hybrid-zoo.rknn',
        'yolo11l-832x480-zoo.rknn',
        'yolo11l-zoo.rknn',
        'yolo11s-640x384-zoo.rknn',
        'yolo11s-zoo.rknn',
        'yolov8m-zoo.rknn',
        'yolov8s-zoo.rknn',
        'yolov8n-640x384-zoo.rknn',
        'yolov8n-zoo.rknn',
    )
    for name in candidates:
        path = os.path.join(pkg_vision, 'models', name)
        if os.path.isfile(path):
            return path
    return os.path.join(pkg_vision, 'models', 'yolo11s-zoo.rknn')


def generate_launch_description():

    pkg_share = get_package_share_directory('umeonigiri_autonomy')
    pkg_vision = get_package_share_directory('umeonigiri_vision')
    pkg_moveit = get_package_share_directory('umeonigiri_moveit_config')
    fastsam_model_path = ''
    # Prefer 16:9 native FastSAM-x_640x352 for accurate class-agnostic desk/small-object proposals.
    for _name in ('FastSAM-x_640x352.rknn', 'FastSAM_S.rknn'):
        _candidate = os.path.join(pkg_vision, 'models', _name)
        if os.path.isfile(_candidate):
            fastsam_model_path = _candidate
            break
    # Keep 2 YOLO NPU workers by default (FastSAM runs on demand on core 2).
    default_vision_workers = '2'

    serial_port_arg = DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyUSB0',
        description='Serial device connected to ESP32 UART (GPIO16/17)')

    serial_baud_arg = DeclareLaunchArgument(
        'serial_baud', default_value='115200',
        description='Baudrate for ESP32 UART')

    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port', default_value='/dev/ttyUSB1',
        description='Serial device connected to LD-D500 LiDAR (serial_bridge と被らないこと)')

    nav_mode_arg = DeclareLaunchArgument(
        'nav_mode', default_value='mapping',
        description='自己位置モード: mapping（SLAM地図作成）または localization（事前地図自律走行）')

    localization_backend_arg = DeclareLaunchArgument(
        'localization_backend', default_value='amcl',
        description='localization 時の推定器: amcl または slam_toolbox')

    controller_profile_arg = DeclareLaunchArgument(
        'controller_profile', default_value='mppi',
        description='追従コントローラ: mppi（Ackermann MPPI・動的回避）または rpp（超低CPU切り返しRPP）')
    use_smoother_path_arg = DeclareLaunchArgument(
        'use_smoother_path', default_value='false',
        description='ExactPathTracker 選択時は velocity_smoother をバイパスする (true で従来経路)')

    # Only enable RK3588 big.LITTLE pinning by default on 8+ core ARM64 hosts (Orange Pi 5 Max).
    default_rk3588_affinity = (
        'true'
        if platform.machine().lower() in ('aarch64', 'arm64') and (os.cpu_count() or 0) >= 8
        else 'false'
    )
    rk3588_affinity_arg = DeclareLaunchArgument(
        'rk3588_affinity', default_value=default_rk3588_affinity,
        description='RK3588 big.LITTLE コア割当（A76=4-7: Nav2/SLAM/Vision, A55=0-3: I/O・軽量ノード）')

    map_arg = DeclareLaunchArgument(
        'map', default_value=_default_real_map_yaml(pkg_share),
        description='事前地図パス（amcl は .yaml、slam_toolbox は posegraph プレフィックス）。空なら最新保存地図→同梱地図')

    wheelbase_arg = DeclareLaunchArgument(
        'wheelbase', default_value='0.6075',
        description='前後ステア間ホイールベース [m]（実測後に上書き）')

    max_linear_vel_arg = DeclareLaunchArgument(
        'max_linear_vel', default_value='0.339',
        description='駆動上限速度 [m/s]（FOC 上限 12 rps / 20:1 / φ180mm -> 0.339。meister_robot.yaml と一致）')
    max_steering_deg_arg = DeclareLaunchArgument(
        'max_steering_deg', default_value='30.0',
        description='4WS 機構最大切れ角 [deg]（★要確認★ D3: 30 か 60 以上か。実測後に確定）')
    camera_device_arg = DeclareLaunchArgument(
        'camera_device', default_value='/dev/video0',
        description='カメラデバイス（★要確認★ D4: 車体前/手先/両方。既定は /dev/video0）')
    lidar_mask_box_enabled_arg = DeclareLaunchArgument(
        'lidar_mask_box_enabled', default_value='true',
        description='LiDAR 自機マスクを有効化（★要確認★ 実測後に寸法確定）')
    lidar_mask_box_min_x_arg = DeclareLaunchArgument('lidar_mask_box_min_x', default_value='-0.336')
    lidar_mask_box_max_x_arg = DeclareLaunchArgument('lidar_mask_box_max_x', default_value='0.452')
    lidar_mask_box_min_y_arg = DeclareLaunchArgument('lidar_mask_box_min_y', default_value='-0.224')
    lidar_mask_box_max_y_arg = DeclareLaunchArgument('lidar_mask_box_max_y', default_value='0.224')

    drive_profile_arg = DeclareLaunchArgument(
        'drive_profile', default_value='mainboard_only',
        description='foc_production (enable_foc_bridge=true, foc_baud=460800 sl_proto, FOC wheel feedback) または mainboard_only (ベンチ互換)')
    enable_foc_bridge_arg = DeclareLaunchArgument(
        'enable_foc_bridge', default_value='false',
        description='foc_sensorless 3基板ブリッジ (umeonigiri_foc_bridge) を起動するか')
    foc_baud_arg = DeclareLaunchArgument(
        'foc_baud', default_value='460800',
        description='FOC 3基板のボーレート（foc_sensorless kSerialBaud=460800 と単一定義）')
    foc_protocol_arg = DeclareLaunchArgument(
        'foc_protocol', default_value='sl_proto',
        description='FOC 通信プロトコル（sl_proto: CRC-8 バイナリ本番 / ascii: レガシー CLI）')
    foc_front_port_arg = DeclareLaunchArgument('foc_front_port', default_value='')
    foc_mid_port_arg = DeclareLaunchArgument('foc_mid_port', default_value='')
    foc_rear_port_arg = DeclareLaunchArgument('foc_rear_port', default_value='')
    foc_max_motor_rps_arg = DeclareLaunchArgument(
        'foc_max_motor_rps', default_value='6.0',
        description='FOC 基板あたりの最大モータ回転数 [rps] (Plan B 実測上限 6.0 rps = 0.17 m/s)')

    enable_m5_imu_arg = DeclareLaunchArgument(
        'enable_m5_imu', default_value='false',
        description='M5Stack Tab5 USB IMU ブリッジ (umeonigiri_imu_bridge) を起動するか（通常は main_board BNO055 を使用）')
    imu_port_arg = DeclareLaunchArgument(
        'imu_port', default_value='/dev/ttyACM0',
        description='M5Stack Tab5 USB CDC デバイス')

    use_encoder_feedback_arg = DeclareLaunchArgument(
        'use_encoder_feedback', default_value='false',
        description='FB_STATE の実測車輪エンコーダをオドメトリに使用するか')
    use_foc_wheel_feedback_arg = DeclareLaunchArgument(
        'use_foc_wheel_feedback', default_value='true',
        description='FOC /foc/wheel_states フィードバックをオドメトリに使用するか（foc_production 時は常に true）')

    use_pc_camera_arg = DeclareLaunchArgument(
        'use_pc_camera', default_value='true',
        description='ONNX バックエンド時に pc_camera (/dev/video0) を起動するか（NPU 時は自動で無効）')
    vision_model_arg = DeclareLaunchArgument(
        'vision_model', default_value='',
        description='YOLO model path (empty=auto)')

    vision_backend_arg = DeclareLaunchArgument(
        'vision_backend', default_value='npu',
        description='推論の実行先。npu=RKNN、onnx=ONNX Runtime(CPU)')
    vision_threads_arg = DeclareLaunchArgument(
        'vision_threads', default_value='4',
        description='ONNX inference threads (backend:=onnx 時のみ使用)')
    vision_output_fps_arg = DeclareLaunchArgument(
        'vision_output_fps', default_value='15.0',
        description='NPU 推論ディスパッチ周期 [Hz] (yolo11m-hybrid 2w 実測 22.6Hz 内で 30Hz カメラ 2:1 同期)')
    vision_display_fps_arg = DeclareLaunchArgument(
        'vision_display_fps', default_value='15.0',
        description='Web UI 配信フレームレート上限 [Hz] (帯域・CPU削減と滑らかさの両立)')
    vision_conf_threshold_arg = DeclareLaunchArgument(
        'vision_conf_threshold', default_value='0.35',
        description='YOLO 信頼度しきい値 (ByteTrack 時間合意・クラス投票と併用)')
    vision_tracker_min_hits_arg = DeclareLaunchArgument(
        'vision_tracker_min_hits', default_value='2',
        description='トラッカー確定までの連続ヒット数 (2 で単発誤検出を抑制)')
    vision_annotated_width_arg = DeclareLaunchArgument(
        'vision_annotated_width', default_value='480',
        description='表示用画像の幅 [px] (webnav kMaxEncodeWidth=480 と一致させ二重リサイズ回避)。0 は元解像度')
    vision_npu_workers_arg = DeclareLaunchArgument(
        'vision_npu_workers', default_value=default_vision_workers,
        description='RK3588 NPU 並列ワーカー数 (1..3; core 2 はオンデマンド FastSAM 用に温存)')
    with_arm_arg = DeclareLaunchArgument(
        'with_arm', default_value='true',
        description='実機自動把持ノード (auto_grasp_node, geometry_verified=false でフェイルクローズ) を起動するか')
    active_suspension_enabled_arg = DeclareLaunchArgument(
        'active_suspension_enabled', default_value='false',
        description='実機 active_suspension_controller の機能ゲート（既定 false）')
    active_suspension_geometry_verified_arg = DeclareLaunchArgument(
        'active_suspension_geometry_verified', default_value='false',
        description='active_suspension の実機幾何・極性検証済みゲート（既定 false）')

    serial_port = LaunchConfiguration('serial_port')
    serial_baud = LaunchConfiguration('serial_baud')
    lidar_port = LaunchConfiguration('lidar_port')
    nav_mode = LaunchConfiguration('nav_mode')
    localization_backend = LaunchConfiguration('localization_backend')
    controller_profile = LaunchConfiguration('controller_profile')
    rk3588_affinity = LaunchConfiguration('rk3588_affinity')
    map_path = LaunchConfiguration('map')

    is_mapping = IfCondition(PythonExpression(["'", nav_mode, "' == 'mapping'"]))
    is_amcl = IfCondition(PythonExpression([
        "'", nav_mode, "' == 'localization' and '", localization_backend, "' == 'amcl'"
    ]))
    is_slam_loc = IfCondition(PythonExpression([
        "'", nav_mode, "' == 'localization' and '", localization_backend, "' == 'slam_toolbox'"
    ]))
    use_slam_toolbox = IfCondition(PythonExpression([
        "'", nav_mode, "' == 'mapping' or ('", nav_mode, "' == 'localization' and '",
        localization_backend, "' == 'slam_toolbox')"
    ]))
    use_nav_mode_manager = IfCondition(PythonExpression([
        "'", nav_mode, "' == 'mapping' or '", localization_backend, "' == 'amcl'"
    ]))
    use_rpp = IfCondition(PythonExpression(["'", controller_profile, "' == 'rpp'"]))
    use_mppi = IfCondition(PythonExpression(["'", controller_profile, "' == 'mppi'"]))
    use_exact = IfCondition(PythonExpression([
        "'", controller_profile, "' != 'rpp' and '", controller_profile, "' != 'mppi'"
    ]))
    is_vision_npu = IfCondition(
        PythonExpression(["'", LaunchConfiguration('vision_backend'), "' == 'npu'"]))
    is_vision_onnx = IfCondition(
        PythonExpression(["'", LaunchConfiguration('vision_backend'), "' != 'npu'"]))
    rknn_model_path = PythonExpression([
        "'", LaunchConfiguration('vision_model'), "' or '",
        _default_rknn_model(pkg_vision), "'"
    ])
    vision_labels_path = os.path.join(pkg_vision, 'config', 'coco_labels.txt')

    # RK3588: CPU 0-3 = Cortex-A55, CPU 4-7 = Cortex-A76
    big_core_prefix = PythonExpression([
        "'taskset -c 4-7' if '", rk3588_affinity, "' == 'true' else ''"
    ])
    little_core_prefix = PythonExpression([
        "'taskset -c 0-3' if '", rk3588_affinity, "' == 'true' else ''"
    ])
    nav_rt_prefix = PythonExpression([
        "'taskset -c 4-6' if '", rk3588_affinity, "' == 'true' else ''"
    ])
    io_bridge_prefix = PythonExpression([
        "'taskset -c 0-2' if '", rk3588_affinity, "' == 'true' else ''"
    ])
    aux_ui_prefix = PythonExpression([
        "'taskset -c 3' if '", rk3588_affinity, "' == 'true' else ''"
    ])
    vision_core_prefix = PythonExpression([
        "'taskset -c 6,7' if '", rk3588_affinity, "' == 'true' else ''"
    ])

    pkg_description = get_package_share_directory('umeonigiri_description')
    xacro_file = os.path.join(pkg_description, 'urdf', 'robot.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' with_arm:=', LaunchConfiguration('with_arm')]),
        value_type=str)

    slam_mapping_params = os.path.join(
        pkg_share, 'config', 'real_mapper_params_online_async.yaml'
    )
    slam_loc_params = os.path.join(
        pkg_share, 'config', 'real_mapper_params_localization.yaml'
    )
    nav2_params_file = os.path.join(
        pkg_share, 'config', 'real_nav2_params.yaml'
    )
    rpp_overlay_file = os.path.join(
        pkg_share, 'config', 'rpp_lowspeed_overlay.yaml'
    )
    mppi_overlay_file = os.path.join(
        pkg_share, 'config', 'mppi_overlay.yaml'
    )
    bt_xml_file = os.path.join(
        pkg_share, 'config', 'bt_lowspeed_replan.xml'
    )
    bt_through_xml_file = os.path.join(
        pkg_share, 'config', 'bt_through_poses_precision.xml'
    )

    # Cap OpenMP/BLAS threads to avoid starving real-time nodes
    omp_env = SetEnvironmentVariable('OMP_NUM_THREADS', '2')
    openblas_env = SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '2')

    # SLAM Toolbox, NavModeManager, Map Server, AMCL, RobotStatePublisher, D500 LiDAR,
    # serial/IMU bridges, active_suspension_controller, and auto_grasp_node are all composed
    # into nav2_container below (17 nodes in 1 process) to minimize RSS and FastDDS threads.

    lifecycle_manager_slam = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        prefix=little_core_prefix,
        output='screen',
        condition=is_slam_loc,
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['slam_toolbox'],
            'bond_timeout': 0.0,
        }],
    )

    foc_bridge = Node(
        package='umeonigiri_serial_bridge',
        executable='umeonigiri_foc_bridge',
        name='umeonigiri_foc_bridge',
        prefix=little_core_prefix,
        condition=IfCondition(PythonExpression([
            "'true' if ('", LaunchConfiguration('drive_profile'),
            "' == 'foc_production' or '", LaunchConfiguration('enable_foc_bridge'),
            "'.lower() == 'true') else 'false'"])),
        output='screen',
        parameters=[{
            'front_port': LaunchConfiguration('foc_front_port'),
            'mid_port': LaunchConfiguration('foc_mid_port'),
            'rear_port': LaunchConfiguration('foc_rear_port'),
            'wheelbase': LaunchConfiguration('wheelbase'),
            'max_linear_vel': LaunchConfiguration('max_linear_vel'),
            'max_steering_deg': ParameterValue(
                LaunchConfiguration('max_steering_deg'), value_type=float),
            'max_motor_rps': LaunchConfiguration('foc_max_motor_rps'),
            'cmd_vel_topic': '/chassis/cmd_vel_eff',
            'baud': ParameterValue(LaunchConfiguration('foc_baud'), value_type=int),
            'protocol': LaunchConfiguration('foc_protocol'),
        }],
    )

    intra = [{'use_intra_process_comms': True}]
    smoother_enabled_expr = PythonExpression([
        "'", LaunchConfiguration('use_smoother_path'), "'.lower() == 'true'"
    ])
    ctrl_remaps = [('cmd_vel', PythonExpression([
        "'cmd_vel_nav' if '", LaunchConfiguration('use_smoother_path'),
        "'.lower() == 'true' else 'cmd_vel'"
    ]))]
    smoother_remaps = [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]

    io_composed_nodes = [
        ComposableNode(
            package='robot_state_publisher',
            plugin='robot_state_publisher::RobotStatePublisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
            extra_arguments=intra),
        ComposableNode(
            package='umeonigiri_lidar',
            plugin='D500Node',
            name='d500_node',
            parameters=[{
                'port': lidar_port,
                'baudrate': 230400,
                'frame_id': 'lidar_link',
                'topic_name': '/scan',
                'odom_topic': '/odom',
                'bins': 500,
                'range_min': 0.12,
                'speckle_filter_enabled': True,
                'deskew_enabled': True,
                'tilt_compensation_enabled': True,
                'mask_box_enabled': ParameterValue(
                    LaunchConfiguration('lidar_mask_box_enabled'), value_type=bool),
                'mask_box_min_x': ParameterValue(
                    LaunchConfiguration('lidar_mask_box_min_x'), value_type=float),
                'mask_box_max_x': ParameterValue(
                    LaunchConfiguration('lidar_mask_box_max_x'), value_type=float),
                'mask_box_min_y': ParameterValue(
                    LaunchConfiguration('lidar_mask_box_min_y'), value_type=float),
                'mask_box_max_y': ParameterValue(
                    LaunchConfiguration('lidar_mask_box_max_y'), value_type=float),
            }],
            extra_arguments=intra),
        ComposableNode(
            package='umeonigiri_serial_bridge',
            plugin='umeonigiri_serial_bridge::SerialBridgeNode',
            name='umeonigiri_serial_bridge',
            parameters=[{
                'serial_port': serial_port,
                'baud': serial_baud,
                'wheelbase': LaunchConfiguration('wheelbase'),
                'max_linear_vel': LaunchConfiguration('max_linear_vel'),
                'max_steering_deg': ParameterValue(
                    LaunchConfiguration('max_steering_deg'), value_type=float),
                'use_encoder_feedback': LaunchConfiguration('use_encoder_feedback'),
                'use_foc_wheel_feedback': ParameterValue(PythonExpression([
                    "'true' if '", LaunchConfiguration('drive_profile'),
                    "' == 'foc_production' else '", LaunchConfiguration('use_foc_wheel_feedback'),
                    "'"
                ]), value_type=bool),
                'imu_topic': PythonExpression([
                    "'/esp32/imu/data' if '", LaunchConfiguration('enable_m5_imu'),
                    "'.lower() == 'true' else '/imu/data'"
                ]),
                'imu_use_differential_yaw': True,
                'imu_wz_fusion_gain': 0.90,
                'publish_odom': True,
                'publish_odom_tf': True,
                'odom_rate_hz': 50.0,
            }],
            extra_arguments=intra),
        ComposableNode(
            package='umeonigiri_serial_bridge',
            plugin='umeonigiri_serial_bridge::ImuBridgeNode',
            name='umeonigiri_imu_bridge',
            parameters=[{'serial_port': LaunchConfiguration('imu_port')}],
            extra_arguments=intra,
            condition=IfCondition(LaunchConfiguration('enable_m5_imu'))),
        ComposableNode(
            package='umeonigiri_autonomy',
            plugin='umeonigiri_autonomy::ActiveSuspensionControllerNode',
            name='active_suspension_controller',
            parameters=[{
                'use_sim_time': False,
                'enabled': ParameterValue(
                    LaunchConfiguration('active_suspension_enabled'), value_type=bool),
                'geometry_verified': ParameterValue(
                    LaunchConfiguration('active_suspension_geometry_verified'), value_type=bool),
            }],
            extra_arguments=intra),
    ]

    aux_composed_nodes = [
        ComposableNode(
            package='umeonigiri_moveit_config',
            plugin='umeonigiri_moveit_config::AutoGraspNode',
            name='auto_grasp_node',
            parameters=[
                os.path.join(pkg_moveit, 'config', 'auto_grasp_real.yaml'),
                {'use_sim_time': False},
            ],
            extra_arguments=intra,
            condition=IfCondition(LaunchConfiguration('with_arm'))),
        ComposableNode(
            package='umeonigiri_webnav',
            plugin='umeonigiri_webnav::WebnavNode',
            name='umeonigiri_webnav_workers',
            parameters=[{
                'use_sim_time': False,
                'maps_dir': os.environ.get(
                    'MEISTER_MAPS_DIR',
                    os.path.join(os.path.expanduser('~'), '.local', 'share',
                                 'meister', 'maps')),
                'builtin_maps_dir': os.path.join(pkg_share, 'maps'),
            }],
            extra_arguments=intra),
    ]

    yolo_grasp_node = ComposableNode(
        package='umeonigiri_vision',
        plugin='umeonigiri_vision::YoloGraspComponent',
        name='yolo_grasp',
        parameters=[{
            'model': rknn_model_path,
            'labels': vision_labels_path,
            'device': LaunchConfiguration('camera_device'),
            # Native YUYV 640x360@30fps avoids MJPG decode overhead and matches YOLO coord space.
            'capture_width': 640,
            'capture_height': 360,
            'coord_width': 640,
            'coord_height': 360,
            'conf': LaunchConfiguration('vision_conf_threshold'),
            'iou': 0.45,
            'display_fps': LaunchConfiguration('vision_display_fps'),
            'output_fps': LaunchConfiguration('vision_output_fps'),
            'annotated_width': LaunchConfiguration('vision_annotated_width'),
            'npu_workers': LaunchConfiguration('vision_npu_workers'),
            'opencv_threads': 1,
            'tracker_enabled': True,
            'tracker_min_hits': LaunchConfiguration('vision_tracker_min_hits'),
            'tracker_max_missed': 4,
            'tracker_max_emit_missed': 2,
            'auto_low_light_enhance': True,
            'use_topic_input': False,
            'class_agnostic_grasp_fallback': False,
            'dual_scale_enabled': False,
            'compute_grasp_in_node': True,
            'fastsam_model': fastsam_model_path,
            'fastsam_all_enabled': True,
            'fastsam_all_interval_s': 0.30,
            'fastsam_all_conf': 0.26,
            'fastsam_min_area_ratio': 0.0010,
            'fastsam_max_area_ratio': 0.48,
            'fastsam_refine_target': False,
            'fastsam_refine_interval_s': 0.25,
            'roi_zoom_ratio': 1.0,
            'camera_dynamic_fps': False,
            'camera_power_line_hz': 50,
        }],
        extra_arguments=intra,
        condition=is_vision_npu)

    vision_grasp_container = ComposableNodeContainer(
        name='vision_grasp_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        parameters=[{'thread_num': 2}],
        prefix=vision_core_prefix,
        output='screen',
        condition=is_vision_npu,
        composable_node_descriptions=[yolo_grasp_node],
    )

    nav_localization_nodes = [
        ComposableNode(
            package='umeonigiri_autonomy',
            plugin='umeonigiri_autonomy::NavModeManager',
            name='nav_mode_manager',
            parameters=[{
                'slam_node': '/slam_toolbox',
                'map_server_node': '/map_server',
                'amcl_node': '/amcl',
                'initial_mode': nav_mode,
                'use_sim_time': False,
                'map_yaml': map_path,
                'maps_dir': os.environ.get(
                    'MEISTER_MAPS_DIR',
                    os.path.join(os.path.expanduser('~'), '.local', 'share',
                                 'meister', 'maps')),
                'builtin_maps_dir': os.path.join(pkg_share, 'maps'),
            }],
            extra_arguments=intra,
            condition=use_nav_mode_manager),
        ComposableNode(
            package='nav2_map_server', plugin='nav2_map_server::MapServer',
            name='map_server',
            parameters=[nav2_params_file, {'yaml_filename': map_path}],
            extra_arguments=intra, condition=use_nav_mode_manager),
        ComposableNode(
            package='nav2_amcl', plugin='nav2_amcl::AmclNode',
            name='amcl', parameters=[nav2_params_file],
            extra_arguments=intra, condition=use_nav_mode_manager),
        ComposableNode(
            package='slam_toolbox',
            plugin='slam_toolbox::AsynchronousSlamToolbox',
            name='slam_toolbox',
            parameters=[slam_mapping_params, {'use_sim_time': False}],
            extra_arguments=intra,
            condition=use_nav_mode_manager),
        ComposableNode(
            package='slam_toolbox',
            plugin='slam_toolbox::LocalizationSlamToolbox',
            name='slam_toolbox',
            parameters=[slam_loc_params, {'use_sim_time': False, 'map_file_name': map_path}],
            extra_arguments=intra,
            condition=is_slam_loc),
    ]

    def make_nav_rt_container(condition, controller_params):
        return ComposableNodeContainer(
            name='nav_rt_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            parameters=[nav2_params_file, {'thread_num': 3}],
            prefix=nav_rt_prefix,
            output='screen',
            condition=condition,
            composable_node_descriptions=nav_localization_nodes + [
                ComposableNode(
                    package='nav2_controller', plugin='nav2_controller::ControllerServer',
                    name='controller_server', parameters=controller_params,
                    remappings=ctrl_remaps, extra_arguments=intra),
                ComposableNode(
                    package='nav2_planner', plugin='nav2_planner::PlannerServer',
                    name='planner_server', parameters=[nav2_params_file], extra_arguments=intra),
                ComposableNode(
                    package='nav2_bt_navigator', plugin='nav2_bt_navigator::BtNavigator',
                    name='bt_navigator',
                    parameters=[nav2_params_file, {
                        'default_nav_to_pose_bt_xml': bt_xml_file,
                        'default_nav_through_poses_bt_xml': bt_through_xml_file,
                    }],
                    extra_arguments=intra),
                ComposableNode(
                    package='nav2_velocity_smoother',
                    plugin='nav2_velocity_smoother::VelocitySmoother',
                    name='velocity_smoother', parameters=[nav2_params_file],
                    remappings=smoother_remaps, extra_arguments=intra),
                ComposableNode(
                    package='nav2_behaviors', plugin='behavior_server::BehaviorServer',
                    name='behavior_server', parameters=[nav2_params_file],
                    remappings=ctrl_remaps, extra_arguments=intra),
                ComposableNode(
                    package='nav2_map_server', plugin='nav2_map_server::MapSaver',
                    name='map_saver', parameters=[nav2_params_file], extra_arguments=intra),
                ComposableNode(
                    package='nav2_lifecycle_manager',
                    plugin='nav2_lifecycle_manager::LifecycleManager',
                    name='lifecycle_manager', parameters=[nav2_params_file], extra_arguments=intra),
            ],
        )

    io_bridge_container = ComposableNodeContainer(
        name='io_bridge_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        parameters=[{'thread_num': 3}],
        prefix=io_bridge_prefix,
        output='screen',
        composable_node_descriptions=io_composed_nodes,
    )

    aux_ui_container = ComposableNodeContainer(
        name='aux_ui_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        parameters=[{'thread_num': 2}],
        prefix=aux_ui_prefix,
        output='screen',
        composable_node_descriptions=aux_composed_nodes,
    )

    nav_rt_container_mppi = make_nav_rt_container(
        use_mppi, [nav2_params_file, mppi_overlay_file])
    nav_rt_container_rpp = make_nav_rt_container(
        use_rpp, [nav2_params_file, rpp_overlay_file])
    nav_rt_container_exact = make_nav_rt_container(
        use_exact, [nav2_params_file])

    arm_serial_bridge = Node(
        package='umeonigiri_moveit_config',
        executable='arm_serial_bridge',
        name='arm_serial_bridge',
        prefix=little_core_prefix,
        output='screen',
        parameters=[os.path.join(pkg_moveit, 'config', 'auto_grasp_real.yaml')],
        condition=IfCondition(LaunchConfiguration('with_arm')),
    )

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_vision, 'launch', 'pc_vision.launch.py')),
        condition=is_vision_onnx,
        launch_arguments={
            'use_pc_camera': LaunchConfiguration('use_pc_camera'),
            'backend': LaunchConfiguration('vision_backend'),
            'model_path': LaunchConfiguration('vision_model'),
            'inference_threads': LaunchConfiguration('vision_threads'),
            'output_fps': LaunchConfiguration('vision_output_fps'),
            'annotated_width': LaunchConfiguration('vision_annotated_width'),
            'npu_workers': LaunchConfiguration('vision_npu_workers'),
            'node_prefix': vision_core_prefix,
            'device': LaunchConfiguration('camera_device'),
        }.items()
    )

    return LaunchDescription([
        omp_env,
        openblas_env,
        serial_port_arg,
        serial_baud_arg,
        lidar_port_arg,
        nav_mode_arg,
        localization_backend_arg,
        controller_profile_arg,
        use_smoother_path_arg,
        rk3588_affinity_arg,
        map_arg,
        wheelbase_arg,
        max_linear_vel_arg,
        max_steering_deg_arg,
        camera_device_arg,
        lidar_mask_box_enabled_arg,
        lidar_mask_box_min_x_arg,
        lidar_mask_box_max_x_arg,
        lidar_mask_box_min_y_arg,
        lidar_mask_box_max_y_arg,
        drive_profile_arg,
        enable_foc_bridge_arg,
        foc_baud_arg,
        foc_protocol_arg,
        foc_front_port_arg,
        foc_mid_port_arg,
        foc_rear_port_arg,
        foc_max_motor_rps_arg,
        enable_m5_imu_arg,
        imu_port_arg,
        use_encoder_feedback_arg,
        use_foc_wheel_feedback_arg,
        use_pc_camera_arg,
        vision_model_arg,
        vision_backend_arg,
        vision_threads_arg,
        vision_output_fps_arg,
        vision_display_fps_arg,
        vision_conf_threshold_arg,
        vision_tracker_min_hits_arg,
        vision_annotated_width_arg,
        vision_npu_workers_arg,
        with_arm_arg,
        active_suspension_enabled_arg,
        active_suspension_geometry_verified_arg,
        LogInfo(msg='=== Starting Real Robot Navigation (Orange Pi 5 Max / RK3588 Optimized) ==='),
        LogInfo(msg='Make sure your hardware (LD-D500 LiDAR, ESP32) is connected!'),

        lifecycle_manager_slam,

        foc_bridge,

        io_bridge_container,
        nav_rt_container_mppi,
        nav_rt_container_rpp,
        nav_rt_container_exact,
        aux_ui_container,

        vision_grasp_container,
        vision,
    ])
