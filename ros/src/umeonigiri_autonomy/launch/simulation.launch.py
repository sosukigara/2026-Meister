import math
import os
import random
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Spawn poses per world.
SPAWN = {
    'grasp_arena': (0.0, 0.0, 0.1),
    'warehouse': (0, 0, 0.1),
    'maze': (-4.0, -4.0, 0.1),
    'dynamic_obstacle': (-4.0, -4.0, 0.1),
    'empty': (0, 0, 0.1),
    'stairs': (0.0, 0.0, 0.1),
}

ARM_GZ_JOINTS = (
    'virtual_joint1',
    'virtual_joint2',
    'virtual_joint3',
    'virtual_joint4',
    'virtual_gripper_joint',
    'virtual_gripper_right_joint',
)
GRASPABLE_MODELS = (
    'grasp_red_can',
    'grasp_green_bottle',
    'grasp_orange_box',
)


def load_worlds():
    """config/worlds.yaml を読む。SDF 名と gz の world 名の唯一の定義。"""
    path = os.path.join(get_package_share_directory('umeonigiri_autonomy'),
                        'config', 'worlds.yaml')
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def inject_vision_target(world_text, fragment_text, texture_path):
    """計測用フラグメントを world 末尾へ差し込む（既定ワールドは無変更）。"""
    target = fragment_text.replace('__TEXTURE_PATH__', texture_path)
    if '__TEXTURE_PATH__' in target:
        raise RuntimeError('ビジョン対象のテクスチャ名が未解決です')
    return re.subn(r'</world>', target.strip() + '\n  </world>', world_text, count=1)


def _randomize_grasp_arena_objects(world_text):
    """Scatter graspable targets at collision-free random spots across grasp_arena."""
    obstacles = [(0.0, 0.0, 0.70), (2.2, 1.8, 0.65), (2.0, -1.9, 0.75),
                 (-2.1, 1.6, 0.60), (-1.9, -1.8, 0.90)]
    model_z = {
        'grasp_red_can': 0.045,
        'grasp_green_bottle': 0.050,
        'grasp_orange_box': 0.042,
    }
    placed = []
    rng = random.SystemRandom()
    for name, z in model_z.items():
        chosen = None
        for _ in range(200):
            x = rng.uniform(-3.0, 3.0)
            y = rng.uniform(-3.0, 3.0)
            if any(math.hypot(x - ox, y - oy) < r for ox, oy, r in obstacles):
                continue
            if any(math.hypot(x - px, y - py) < 0.70 for px, py in placed):
                continue
            chosen = (round(x, 3), round(y, 3))
            break
        if chosen is None:
            chosen = (1.2 + 0.5 * len(placed), 0.0)
        placed.append(chosen)
        pattern = rf'(<model name="{name}">\s*<pose>)[^<]+(</pose>)'
        world_text = re.sub(
            pattern, rf'\g<1>{chosen[0]} {chosen[1]} {z} 0 0 0\g<2>', world_text, count=1)
    return world_text


def _resolve_world(context):
    world_key = context.launch_configurations['world']
    gui = context.launch_configurations.get('gui', 'true') == 'true'
    entry = load_worlds()[world_key]
    spawn = SPAWN[world_key]
    pkg_nav = get_package_share_directory('umeonigiri_autonomy')
    world_path = os.path.join(pkg_nav, 'worlds', entry['sdf'])
    # Optional physics step override via a /tmp copy of the world SDF.
    physics_step = context.launch_configurations.get('physics_step', '')
    # Optional textured vision target in arm camera FOV.
    vision_target = context.launch_configurations.get('vision_target', 'false') == 'true'
    randomize_objects = (
        world_key == 'grasp_arena'
        and context.launch_configurations.get('randomize_objects', 'true').lower() == 'true'
    )
    if vision_target and world_key != 'maze':
        raise RuntimeError('vision_target は maze 専用です ( spawn 位置が固定 )')
    if physics_step or vision_target or randomize_objects:
        with open(world_path, encoding='utf-8') as handle:
            text = handle.read()
        if randomize_objects:
            text = _randomize_grasp_arena_objects(text)
        if physics_step:
            text, count = re.subn(
                r'<max_step_size>[^<]+</max_step_size>',
                f'<max_step_size>{physics_step}</max_step_size>', text, count=1)
            if count != 1:
                raise RuntimeError(f'max_step_size が 1 つではありません: {world_path}')
        if vision_target:
            fragment = os.path.join(pkg_nav, 'worlds', 'vision_target.sdf')
            texture = os.path.join(pkg_nav, 'worlds', 'detection_target.jpg')
            with open(fragment, encoding='utf-8') as handle:
                text, count = inject_vision_target(text, handle.read(), texture)
            if count != 1:
                raise RuntimeError(f'</world> が 1 つではありません: {world_path}')
        suffix = f'step_{physics_step}' if physics_step else 'nominal'
        if vision_target:
            suffix += '_vision'
        # Deterministic per world/suffix/domain path instead of a fresh NamedTemporaryFile:
        # the fast-launch plan cache reuses this path, and random files leaked in /tmp.
        # Random object placement (grasp_arena) happens when the plan is compiled and is
        # kept fixed while the cached plan is reused.
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        target_path = f'/tmp/meister_{world_key}_{suffix}_d{domain}.sdf'
        fd, tmp_path = tempfile.mkstemp(
            prefix=f'meister_{world_key}_{suffix}_',
            suffix='.tmp',
            dir='/tmp',
        )
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as handle:
                handle.write(text)
            os.replace(tmp_path, target_path)
        except Exception:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
            raise
        world_path = target_path
        # Sweep older randomized / previous-run copies for this world.
        for name in os.listdir('/tmp'):
            if (name.startswith(f'meister_{world_key}_') and name.endswith('.sdf')
                    and name != os.path.basename(target_path)):
                try:
                    os.unlink(os.path.join('/tmp', name))
                except OSError:
                    pass
    # '-s' runs headless server only (avoids GUI software-rendering overhead).
    gz_args = f'-r {world_path}' if gui else f'-s -r {world_path}'
    # Only pass -z when explicitly requested (throttles sensor updates).
    update_rate = context.launch_configurations.get('sim_update_rate', '')
    if update_rate:
        gz_args += f' -z {update_rate}'
    return [
        SetLaunchConfiguration('gz_args', gz_args),
        SetLaunchConfiguration('spawn_x', str(spawn[0])),
        SetLaunchConfiguration('spawn_y', str(spawn[1])),
        SetLaunchConfiguration('spawn_z', str(spawn[2])),
        SetLaunchConfiguration('world_name', entry['world_name']),
        SetLaunchConfiguration('clock_topic', f'/world/{entry["world_name"]}/clock'),
    ]


def _build_bridges(context):
    with_arm = context.launch_configurations.get('with_arm', 'false').lower() == 'true'
    world_key = context.launch_configurations.get('world', 'grasp_arena')
    clock_topic = context.launch_configurations['clock_topic']

    control_args = [
        f'{clock_topic}@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/umeonigiri_bot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
        '/model/umeonigiri_bot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/umeonigiri_bot/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    for susp in ('rocker_left', 'rocker_right', 'bogie_left', 'bogie_right'):
        control_args.append(f'/gz/chassis/{susp}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')
    for steer in ('steer_fl', 'steer_fr', 'steer_rl', 'steer_rr'):
        control_args.append(f'/gz/chassis/{steer}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')
    for wheel in ('wheel_fl', 'wheel_fr', 'wheel_ml', 'wheel_mr', 'wheel_rl', 'wheel_rr'):
        control_args.append(f'/gz/chassis/{wheel}/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double')
    if with_arm:
        # arm_gazebo_bridge publishes arm /joint_states; chassis_4ws_gazebo_bridge publishes chassis /joint_states.
        control_args.append('/gz/arm/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model')
        for joint in ARM_GZ_JOINTS:
            control_args.append(f'/gz/arm/{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')
        if world_key == 'grasp_arena':
            for model in GRASPABLE_MODELS:
                control_args.append(f'/gz/model/{model}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose')
                control_args.append(f'/gz/arm/attach/{model}@std_msgs/msg/Empty]gz.msgs.Empty')
                control_args.append(f'/gz/arm/detach/{model}@std_msgs/msg/Empty]gz.msgs.Empty')

    # Isolate camera image transport so image frames cannot stall /clock, /cmd_vel, or arm cmd_pos.
    control_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_control_bridge',
        arguments=control_args,
        remappings=[
            (clock_topic, '/clock'),
            ('/model/umeonigiri_bot/odometry', '/odom'),
            ('/model/umeonigiri_bot/tf', '/tf'),
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    chassis_4ws_bridge = Node(
        package='umeonigiri_autonomy',
        executable='chassis_4ws_gazebo_bridge',
        name='chassis_4ws_gazebo_bridge',
        parameters=[{'use_sim_time': True, 'max_wheel_speed_mps': 0.396}],
        output='screen',
    )
    active_suspension = Node(
        package='umeonigiri_autonomy',
        executable='active_suspension_controller',
        name='active_suspension_controller',
        parameters=[{'use_sim_time': True, 'enabled': True, 'geometry_verified': True}],
        output='screen',
    )
    # Use ros_gz_bridge structured `bridges` params so `lazy: True` actually takes effect
    # (CLI topic args in Jazzy parameter_bridge ignore a top-level `lazy` parameter).
    camera_bridges = {
        'arm_camera': {
            'ros_topic_name': '/arm_camera/image_raw',
            'gz_topic_name': '/arm_camera_image',
            'ros_type_name': 'sensor_msgs/msg/Image',
            'gz_type_name': 'gz.msgs.Image',
            'direction': 'GZ_TO_ROS',
            'lazy': True,
        },
    }
    camera_bridge_names = ['arm_camera']
    if not with_arm:
        camera_bridges['base_camera'] = {
            'ros_topic_name': '/camera/image_raw',
            'gz_topic_name': '/camera_image',
            'ros_type_name': 'sensor_msgs/msg/Image',
            'gz_type_name': 'gz.msgs.Image',
            'direction': 'GZ_TO_ROS',
            'lazy': True,
        }
        camera_bridge_names.insert(0, 'base_camera')

    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_camera_bridge',
        parameters=[{
            'use_sim_time': True,
            'bridge_names': camera_bridge_names,
            'bridges': camera_bridges,
        }],
        output='screen',
    )
    return [control_bridge, camera_bridge, chassis_4ws_bridge, active_suspension]


def generate_launch_description():
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items()
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'umeonigiri_bot', '-topic', '/robot_description', '-x',
                   LaunchConfiguration('spawn_x'), '-y', LaunchConfiguration('spawn_y'),
                   '-z', LaunchConfiguration('spawn_z')],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='grasp_arena',
                              description='World to load: grasp_arena, warehouse, maze, dynamic_obstacle, empty, or stairs'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Gazebo GUI を出すか。false でサーバ単体 (ヘッドレス)'),
        DeclareLaunchArgument('with_arm', default_value='false',
                              description='アーム用 Gazebo ブリッジを有効にするか'),
        DeclareLaunchArgument('sim_update_rate', default_value='',
                              description='gz sim -z。空ならワールド既定'),
        DeclareLaunchArgument('physics_step', default_value='',
                              description='/tmp にコピーした SDF の max_step_size。空なら無変更'),
        DeclareLaunchArgument('vision_target', default_value='false',
                              description='maze に計測用テクスチャ対象を追加 (真実のカメラ認識ではない)'),
        DeclareLaunchArgument('randomize_objects', default_value='true',
                              description='grasp_arena の把持対象をランダム配置するか'),
        OpaqueFunction(function=_resolve_world),
        gazebo,
        spawn_robot,
        OpaqueFunction(function=_build_bridges),
    ])
