"""Unified Sim/Real launch for eye-in-hand MoveIt 2 autonomous grasping."""

# Simulation (Gazebo Harmonic + articulated eye-in-hand arm + MoveIt 2 + Vision + RViz):
#     ros2 launch umeonigiri_moveit_config auto_grasp.launch.py mode:=sim
#
# Real robot (Orange Pi 5 Max + ESP32 + USB eye-in-hand camera + MoveIt 2):
#     ros2 launch umeonigiri_moveit_config auto_grasp.launch.py mode:=real

import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


ARM_GZ_JOINTS = (
    'virtual_joint1',
    'virtual_joint2',
    'virtual_joint3',
    'virtual_joint4',
    'virtual_gripper_joint',
    'virtual_gripper_right_joint',
)
# Used only when a custom profile omits arm_gazebo_bridge.graspable_models.
DEFAULT_GRASPABLE_MODELS = (
    'grasp_red_can',
    'grasp_green_bottle',
    'grasp_orange_box',
)


def _load_profile(profile_yaml: str):
    """Read the selected YAML so URDF args and Gazebo topics share one source."""
    with open(profile_yaml, encoding='utf-8') as stream:
        profile = yaml.safe_load(stream) or {}
    grasp = (profile.get('auto_grasp_node') or {}).get('ros__parameters') or {}
    bridge = (profile.get('arm_gazebo_bridge') or {}).get('ros__parameters') or {}
    return grasp, bridge


def _resolve_rknn_model(vision_share: str) -> str:
    """Find the best available RKNN model in umeonigiri_vision/models."""
    candidates = (
        'yolo11m-zoo.rknn',
        'yolov8m-zoo.rknn',
        'yolo11s-zoo.rknn',
        'yolov8s-zoo.rknn',
        'yolov8n-zoo.rknn',
    )
    for name in candidates:
        path = os.path.join(vision_share, 'models', name)
        if os.path.isfile(path):
            return path
    return ''


def _detector_geometry_params(grasp_params: dict, bridge_params: dict) -> dict:
    """Build sim_target_detector camera/arm geometry overrides matching the active profile YAML."""
    geom = {}
    for key in (
        'horizontal_fov_rad',
        'camera_wrist_xyz',
        'camera_wrist_rpy',
        'arm_z0_m',
        'arm_l1_m',
        'arm_l2_m',
        'arm_l3_m',
        'self_mask_bottom_ratio',
    ):
        if key in grasp_params:
            geom[key] = grasp_params[key]
    if 'arm_mount_xyz' in bridge_params:
        geom['arm_mount_xyz'] = bridge_params['arm_mount_xyz']
    if 'grasp_plane_z' in grasp_params:
        geom['floor_z_in_arm_base'] = float(grasp_params['grasp_plane_z']) - 0.042
    return geom


def _build_vision_actions(
    mode: str,
    detector: str,
    backend: str,
    camera_device: str,
    use_sim_time: bool,
    grasp_params: dict,
    bridge_params: dict,
):
    """Create color-agnostic vision nodes: YOLO + sub-pixel landmark refinement (no HSV color)."""
    if mode == 'real':
        vision_share = get_package_share_directory('umeonigiri_vision')
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(vision_share, 'launch', 'pc_vision.launch.py')
                ),
                launch_arguments={
                    'backend': backend,
                    'device': camera_device,
                    'camera_width': str(grasp_params.get('image_width', 640)),
                    'camera_height': str(grasp_params.get('image_height', 360)),
                    'camera_fps': str(float(grasp_params.get('camera_rate_hz', 30))),
                    'use_pc_camera': 'true',
                }.items(),
            )
        ]

    det_geom = _detector_geometry_params(grasp_params, bridge_params)

    if detector == 'vision':
        return [
            Node(
                package='umeonigiri_moveit_config',
                executable='sim_target_detector',
                name='sim_target_detector',
                output='screen',
                parameters=[
                    {
                        **det_geom,
                        'detector_mode': 'vision',
                        'image_topic': '/arm_camera/image_raw',
                        'use_sim_time': use_sim_time,
                    }
                ],
            )
        ]

    vision_share = get_package_share_directory('umeonigiri_vision')

    # Route YOLO output to /yolo/detections so sim_target_detector refines every YOLO box
    # to a sub-pixel grayscale visual landmark (zero HSV color detection).
    yolo_remaps = [
        ('detections', '/yolo/detections'),
        ('detection_image', '/yolo/detection_image'),
    ]

    actions = []
    if backend == 'npu':
        model = _resolve_rknn_model(vision_share)
        if model:
            actions.append(
                Node(
                    package='umeonigiri_vision',
                    executable='yolo_grasp_node',
                    name='yolo_grasp',
                    output='screen',
                    remappings=yolo_remaps,
                    parameters=[
                        {
                            'model': model,
                            'labels': os.path.join(
                                vision_share, 'config', 'coco_labels.txt'
                            ),
                            'device': camera_device,
                            'image_topic': '/arm_camera/image_raw',
                            'use_topic_input': True,
                            'detection_fps': 0.0,
                            'display_fps': 10.0,
                            'compute_grasp_in_node': False,
                            'class_agnostic_grasp_fallback': False,
                            'frame_id': 'virtual_arm_camera_optical_frame',
                            'conf': 0.35,
                            'iou': 0.45,
                            'use_sim_time': use_sim_time,
                        }
                    ],
                )
            )
        else:
            onnx_candidates = (
                os.environ.get('MEISTER_VISION_MODEL', ''),
                os.path.join(vision_share, 'models', 'yolov8n.onnx'),
            )
            if any(p and os.path.isfile(p) for p in onnx_candidates):
                actions.append(
                    LogInfo(msg='[auto_grasp] RKNN model not found; falling back to ONNX.')
                )
                actions.append(
                    Node(
                        package='umeonigiri_vision',
                        executable='detection_node',
                        name='umeonigiri_vision',
                        output='screen',
                        remappings=yolo_remaps,
                        parameters=[
                            {
                                'image_topic': '/arm_camera/image_raw',
                                'conf_threshold': 0.35,
                                'iou_threshold': 0.45,
                                'rate': 5.0,
                                'inference_threads': 1,
                                'use_sim_time': use_sim_time,
                            }
                        ],
                    )
                )
            else:
                actions.append(
                    LogInfo(
                        msg='[auto_grasp] Neither RKNN nor ONNX model found; using '
                        'grayscale structural landmark detection.'
                    )
                )
    else:
        onnx_candidates = (
            os.environ.get('MEISTER_VISION_MODEL', ''),
            os.path.join(vision_share, 'models', 'yolov8n.onnx'),
        )
        has_onnx = any(p and os.path.isfile(p) for p in onnx_candidates)
        if has_onnx:
            actions.append(
                Node(
                    package='umeonigiri_vision',
                    executable='detection_node',
                    name='umeonigiri_vision',
                    output='screen',
                    remappings=yolo_remaps,
                    parameters=[
                        {
                            'image_topic': '/arm_camera/image_raw',
                            'conf_threshold': 0.35,
                            'iou_threshold': 0.45,
                            'rate': 5.0,
                            'inference_threads': 1,
                            'use_sim_time': use_sim_time,
                        }
                    ],
                )
            )
        else:
            actions.append(
                LogInfo(
                    msg='[auto_grasp] yolov8n.onnx not found; using color-agnostic '
                    'grayscale structural landmark detection (no HSV color).'
                )
            )

    refiner_mode = 'yolo' if detector == 'yolo_strict' else 'yolo_or_vision'
    actions.append(
        Node(
            package='umeonigiri_moveit_config',
            executable='sim_target_detector',
            name='sim_target_detector',
            output='screen',
            parameters=[
                {
                    **det_geom,
                    'detector_mode': refiner_mode,
                    'image_topic': '/arm_camera/image_raw',
                    'yolo_topic': '/yolo/detections',
                    'use_sim_time': use_sim_time,
                }
            ],
        )
    )
    return actions


def _resolve_world_sdf(world_key: str, moveit_share: str):
    if world_key == 'grasp':
        return (
            os.path.join(moveit_share, 'worlds', 'arm_grasp_world.sdf'),
            'arm_grasp_world',
        )
    autonomy_share = get_package_share_directory('umeonigiri_autonomy')
    world_map = {
        'empty': ('empty.sdf', 'empty'),
        'maze': ('maze.sdf', 'my_custom_world'),
        'warehouse': ('warehouse.sdf', 'warehouse'),
    }
    if world_key not in world_map:
        raise RuntimeError(
            f'Invalid world "{world_key}": expected grasp, empty, maze, or warehouse.'
        )
    sdf_name, gz_world_name = world_map[world_key]
    return os.path.join(autonomy_share, 'worlds', sdf_name), gz_world_name


def launch_setup(context, *args, **kwargs):
    """Assemble Gazebo/real hardware, eye-in-hand vision, MoveIt 2, and auto_grasp_node."""
    mode = LaunchConfiguration('mode').perform(context).lower()
    if mode not in ('sim', 'real'):
        raise RuntimeError(f'Invalid mode "{mode}": expected "sim" or "real".')

    is_sim = mode == 'sim'
    with_gazebo = (
        is_sim
        and LaunchConfiguration('with_gazebo').perform(context).lower() == 'true'
    )
    use_sim_time = with_gazebo
    use_affinity = (
        LaunchConfiguration('rk3588_affinity').perform(context).lower() == 'true'
    )
    big_prefix = 'taskset -c 4-7' if use_affinity else ''
    little_prefix = 'taskset -c 0-3' if use_affinity else ''

    moveit_share = get_package_share_directory('umeonigiri_moveit_config')
    config_dir = os.path.join(moveit_share, 'config')
    config_override = LaunchConfiguration('config_file').perform(context).strip()
    profile_yaml = config_override or os.path.join(
        config_dir,
        'auto_grasp_sim.yaml' if is_sim else 'auto_grasp_real.yaml',
    )

    grasp_params, bridge_params = _load_profile(profile_yaml)
    graspable_models = tuple(
        bridge_params.get('graspable_models') or DEFAULT_GRASPABLE_MODELS
    )

    urdf_file = LaunchConfiguration('urdf_file').perform(context)
    urdf_path = os.path.join(
        get_package_share_directory('umeonigiri_description'), 'urdf', urdf_file
    )
    base_link = LaunchConfiguration('base_link').perform(context)

    xacro_mappings = {
        'use_gazebo': 'true' if with_gazebo else 'false',
        'arm_camera_width': str(grasp_params.get('image_width', 1920)),
        'arm_camera_height': str(grasp_params.get('image_height', 1080)),
        'arm_camera_rate': str(grasp_params.get('camera_rate_hz', 30)),
        'arm_camera_hfov': str(grasp_params.get('horizontal_fov_rad', 1.4338)),
    }
    moveit_config = (
        MoveItConfigsBuilder('virtual_arm', package_name='umeonigiri_moveit_config')
        .robot_description(file_path=urdf_path, mappings=xacro_mappings)
        .robot_description_semantic(file_path='config/virtual_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(
            pipelines=['ompl', 'pilz_industrial_motion_planner'],
            default_planning_pipeline='ompl',
        )
        .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
            publish_planning_scene=True,
            publish_geometry_updates=False,
            publish_state_updates=True,
            publish_transforms_updates=False,
        )
        .to_moveit_configs()
    )

    actions = [
        SetEnvironmentVariable('OMP_NUM_THREADS', '2'),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '2'),
    ]

    if with_gazebo:
        world_key = LaunchConfiguration('world').perform(context).lower()
        gz_gui = LaunchConfiguration('gz_gui').perform(context).lower() == 'true'
        world_sdf, gz_world_name = _resolve_world_sdf(world_key, moveit_share)
        gz_args = f'-r {world_sdf}' if gz_gui else f'-s -r {world_sdf}'
        clock_topic = f'/world/{gz_world_name}/clock'

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('ros_gz_sim'),
                        'launch',
                        'gz_sim.launch.py',
                    )
                ),
                launch_arguments={'gz_args': gz_args}.items(),
            )
        )
        actions.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name', 'virtual_arm',
                    '-topic', '/robot_description',
                    '-x', '0.0', '-y', '0.0', '-z', '0.0',
                ],
                output='screen',
            )
        )

        # Omit /world/.../pose/info (heavy full-world Pose_V): arm_gazebo_bridge uses
        # lightweight per-model /gz/model/<name>/pose topics instead.
        control_bridge_args = [
            f'{clock_topic}@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/gz/arm/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ]
        for joint in ARM_GZ_JOINTS:
            control_bridge_args.append(
                f'/gz/arm/{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double'
            )
        for model in graspable_models:
            control_bridge_args.append(
                f'/gz/model/{model}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'
            )
            control_bridge_args.append(
                f'/gz/arm/attach/{model}@std_msgs/msg/Empty]gz.msgs.Empty'
            )
            control_bridge_args.append(
                f'/gz/arm/detach/{model}@std_msgs/msg/Empty]gz.msgs.Empty'
            )

        # Isolate real-time control/clock topics from camera image traffic so large
        # camera frames cannot stall joint cmd_pos delivery in a single-threaded bridge.
        actions.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='gz_control_bridge',
                arguments=control_bridge_args,
                remappings=[
                    (clock_topic, '/clock'),
                ],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )
        actions.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='gz_camera_bridge',
                arguments=[
                    '/arm_camera_image@sensor_msgs/msg/Image[gz.msgs.Image',
                ],
                remappings=[
                    ('/arm_camera_image', '/arm_camera/image_raw'),
                ],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )

    if not is_sim:
        serial_share = get_package_share_directory('umeonigiri_serial_bridge')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        serial_share,
                        'launch',
                        'umeonigiri_serial_bridge.launch.py',
                    )
                ),
                launch_arguments={
                    'serial_port': LaunchConfiguration('serial_port'),
                    'baud': LaunchConfiguration('baud'),
                }.items(),
            )
        )

    detector = LaunchConfiguration('detector').perform(context).lower()
    if detector not in ('auto', 'yolo', 'yolo_strict', 'vision'):
        raise RuntimeError(
            f'Invalid detector "{detector}": expected auto, yolo, yolo_strict, or vision.'
        )
    if detector == 'auto':
        detector = 'yolo'
    vision_backend = LaunchConfiguration('vision_backend').perform(context).lower()
    camera_device = LaunchConfiguration('camera_device').perform(context)
    actions.extend(
        _build_vision_actions(
            mode,
            detector,
            vision_backend,
            camera_device,
            use_sim_time,
            grasp_params,
            bridge_params,
        )
    )

    if not with_gazebo:
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='arm_world_tf',
                prefix=little_prefix,
                arguments=['0', '0', '0', '0', '0', '0', 'world', base_link],
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    actions.append(
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='arm_robot_state_publisher',
            prefix=little_prefix,
            output='screen',
            parameters=[
                moveit_config.robot_description,
                {'use_sim_time': use_sim_time, 'publish_frequency': 30.0},
            ],
        )
    )

    use_move_group = (
        LaunchConfiguration('use_move_group').perform(context).lower() in ('true', '1', 'yes')
    )
    if use_move_group:
        move_group_params = moveit_config.to_dict()
        move_group_params['use_sim_time'] = use_sim_time
        actions.append(
            Node(
                package='moveit_ros_move_group',
                executable='move_group',
                prefix=big_prefix,
                output='screen',
                parameters=[move_group_params],
            )
        )

    if is_sim and with_gazebo:
        actions.append(
            Node(
                package='umeonigiri_moveit_config',
                executable='arm_gazebo_bridge',
                name='arm_gazebo_bridge',
                prefix=little_prefix,
                output='screen',
                parameters=[profile_yaml, {'use_sim_time': use_sim_time}],
            )
        )
    elif is_sim:
        actions.append(
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                prefix=little_prefix,
                parameters=[
                    os.path.join(config_dir, 'ros2_controllers.yaml'),
                    {'use_sim_time': False},
                ],
                remappings=[('/controller_manager/robot_description', '/robot_description')],
                output='screen',
            )
        )
        for ctrl in (
            'joint_state_broadcaster',
            'virtual_arm_controller',
            'virtual_gripper_controller',
        ):
            actions.append(
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=[ctrl, '-c', '/controller_manager'],
                    output='screen',
                )
            )
    else:
        actions.append(
            Node(
                package='umeonigiri_moveit_config',
                executable='arm_serial_bridge',
                name='arm_serial_bridge',
                prefix=little_prefix,
                output='screen',
                parameters=[profile_yaml],
            )
        )

    auto_start_arg = LaunchConfiguration('auto_start').perform(context).strip().lower()
    grasp_overrides = {'use_sim_time': use_sim_time}
    if auto_start_arg in ('true', 'false'):
        grasp_overrides['auto_start'] = auto_start_arg == 'true'

    actions.append(
        Node(
            package='umeonigiri_moveit_config',
            executable='auto_grasp_node',
            name='auto_grasp_node',
            prefix=little_prefix,
            output='screen',
            parameters=[profile_yaml, grasp_overrides],
        )
    )

    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            arguments=['-d', os.path.join(config_dir, 'auto_grasp.rviz')],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.planning_pipelines,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
                {'use_sim_time': use_sim_time},
            ],
        )
    )

    return actions


def generate_launch_description():
    """Declare Sim/Real switch and optional override arguments."""
    is_arm64 = platform.machine().lower() in ('aarch64', 'arm64')
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'mode',
                default_value='sim',
                description='Execution target: "sim" (Gazebo/mock) or "real" (ESP32+camera).',
            ),
            DeclareLaunchArgument(
                'with_gazebo',
                default_value='true',
                description='Launch Gazebo Harmonic articulated arm simulation when mode:=sim.',
            ),
            DeclareLaunchArgument(
                'world',
                default_value='grasp',
                description='Gazebo world: grasp (workbench), empty, maze, or warehouse.',
            ),
            DeclareLaunchArgument(
                'detector',
                default_value='vision',
                description=(
                    'Color-agnostic target detector: vision (lightweight structural landmarks, '
                    'default), yolo (YOLO + sub-pixel refinement), or yolo_strict (YOLO only).'
                ),
            ),
            DeclareLaunchArgument(
                'gz_gui',
                default_value='true',
                description='Show Gazebo GUI window (false runs headless server).',
            ),
            DeclareLaunchArgument(
                'use_rviz',
                default_value='false' if is_arm64 else 'true',
                description='Launch RViz2 with MoveIt + /auto_grasp/markers + /detection_image.',
            ),
            DeclareLaunchArgument(
                'vision_backend',
                default_value='npu' if is_arm64 else 'onnx',
                description='YOLO backend: "npu" (RK3588 RKNN) or "onnx" (CPU).',
            ),
            DeclareLaunchArgument(
                'camera_device',
                default_value='/dev/video0',
                description='V4L2 camera device path used in mode:=real.',
            ),
            DeclareLaunchArgument(
                'serial_port',
                default_value='/dev/ttyUSB0',
                description='ESP32 serial device used in mode:=real.',
            ),
            DeclareLaunchArgument(
                'baud',
                default_value='115200',
                description='ESP32 serial baud rate used in mode:=real.',
            ),
            DeclareLaunchArgument(
                'auto_start',
                default_value='',
                description='Override YAML auto_start ("true" or "false"); empty uses YAML.',
            ),
            DeclareLaunchArgument(
                'config_file',
                default_value='',
                description='Optional custom YAML path overriding sim/real profile.',
            ),
            DeclareLaunchArgument(
                'urdf_file',
                default_value='virtual_arm.urdf.xacro',
                description='Arm URDF filename in umeonigiri_description/urdf/.',
            ),
            DeclareLaunchArgument(
                'base_link',
                default_value='virtual_arm_base_link',
                description='Root link of the arm attached to world frame.',
            ),
            DeclareLaunchArgument(
                'use_move_group',
                default_value='false',
                description=(
                    'Launch MoveIt move_group (optional; auto_grasp_node uses '
                    'analytical 4-DOF IK directly).'
                ),
            ),
            DeclareLaunchArgument(
                'rk3588_affinity',
                default_value='true' if is_arm64 else 'false',
                description='Pin move_group to A76 cores and control/TF to A55 cores.',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
