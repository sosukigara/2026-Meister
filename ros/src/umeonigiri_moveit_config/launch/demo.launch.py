"""Launch MoveIt 2 virtual arm demo with OMPL, Pilz LIN, and RK3588 tuning."""

import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context, *args, **kwargs):
    """Build MoveIt 2, controller, and optional RViz nodes."""
    urdf_file = LaunchConfiguration('urdf_file').perform(context)
    urdf_path = os.path.join(
        get_package_share_directory('umeonigiri_description'), 'urdf', urdf_file
    )
    config_dir = os.path.join(
        get_package_share_directory('umeonigiri_moveit_config'), 'config'
    )
    use_affinity = (
        LaunchConfiguration('rk3588_affinity').perform(context).lower() == 'true'
    )
    use_serial = (
        LaunchConfiguration('use_serial_bridge').perform(context).lower() == 'true'
    )
    big_prefix = 'taskset -c 4-7' if use_affinity else ''
    little_prefix = 'taskset -c 0-3' if use_affinity else ''

    moveit_config = (
        MoveItConfigsBuilder('virtual_arm', package_name='umeonigiri_moveit_config')
        .robot_description(file_path=urdf_path)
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

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        prefix=big_prefix,
        output='screen',
        parameters=[moveit_config.to_dict()],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        prefix=little_prefix,
        output='both',
        parameters=[moveit_config.robot_description],
    )

    base_link = LaunchConfiguration('base_link').perform(context)
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        prefix=little_prefix,
        arguments=['0', '0', '0', '0', '0', '0', 'world', base_link],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        prefix=little_prefix,
        parameters=[os.path.join(config_dir, 'ros2_controllers.yaml')],
        remappings=[('/controller_manager/robot_description', '/robot_description')],
        output='screen',
    )

    spawner_nodes = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '-c', '/controller_manager'],
            output='screen',
        )
        for name in (
            'joint_state_broadcaster',
            'virtual_arm_controller',
            'virtual_gripper_controller',
        )
    ]

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        arguments=[
            '-d',
            PathJoinSubstitution(
                [FindPackageShare('umeonigiri_moveit_config'), 'config', 'moveit.rviz']
            ),
        ],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    serial_bridge_node = Node(
        package='umeonigiri_moveit_config',
        executable='arm_serial_bridge',
        name='arm_serial_bridge',
        prefix=little_prefix,
        output='screen',
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare('umeonigiri_moveit_config'), 'config', 'auto_grasp_real.yaml']
            ),
            {'control_rate_hz': 50.0},
        ],
    )

    control_nodes = (
        [serial_bridge_node] if use_serial else [ros2_control_node, *spawner_nodes]
    )

    return [
        SetEnvironmentVariable('OMP_NUM_THREADS', '2'),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '2'),
        static_tf_node,
        robot_state_publisher_node,
        move_group_node,
        *control_nodes,
        rviz_node,
    ]


def generate_launch_description():
    """Declare launch arguments and return the LaunchDescription."""
    is_arm64 = platform.machine().lower() in ('aarch64', 'arm64')
    urdf_arg = DeclareLaunchArgument(
        'urdf_file',
        default_value='virtual_arm.urdf.xacro',
        description=(
            'URDF filename inside umeonigiri_description/urdf/.'
        ),
    )
    base_link_arg = DeclareLaunchArgument(
        'base_link',
        default_value='virtual_arm_base_link',
        description='Root link attached to world frame.',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false' if is_arm64 else 'true',
        description='Launch RViz2 (defaults to false on aarch64).',
    )
    affinity_arg = DeclareLaunchArgument(
        'rk3588_affinity',
        default_value='true' if is_arm64 else 'false',
        description='Pin move_group to A76 cores and control/TF to A55 cores.',
    )
    serial_arg = DeclareLaunchArgument(
        'use_serial_bridge',
        default_value='false',
        description='Use 50 Hz ESP32 arm_serial_bridge instead of mock ros2_control.',
    )
    return LaunchDescription(
        [
            urdf_arg,
            base_link_arg,
            use_rviz_arg,
            affinity_arg,
            serial_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )
