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
    urdf_file = LaunchConfiguration("urdf_file").perform(context)
    urdf_path = os.path.join(
        get_package_share_directory("umeonigiri_description"), "urdf", urdf_file
    )
    config_dir = os.path.join(
        get_package_share_directory("umeonigiri_moveit_config"), "config"
    )
    use_affinity = LaunchConfiguration("rk3588_affinity").perform(context).lower() == "true"
    use_serial = LaunchConfiguration("use_serial_bridge").perform(context).lower() == "true"
    big_prefix = "taskset -c 4-7" if use_affinity else ""
    little_prefix = "taskset -c 0-3" if use_affinity else ""

    moveit_config = (
        MoveItConfigsBuilder("virtual_arm", package_name="umeonigiri_moveit_config")
        .robot_description(file_path=urdf_path)
        .robot_description_semantic(file_path="config/virtual_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner"],
            default_planning_pipeline="ompl",
        )
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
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
        package="moveit_ros_move_group",
        executable="move_group",
        prefix=big_prefix,
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        prefix=little_prefix,
        output="both",
        parameters=[moveit_config.robot_description],
    )

    base_link = LaunchConfiguration("base_link").perform(context)
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        prefix=little_prefix,
        arguments=["0", "0", "0", "0", "0", "0", "world", base_link],
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        prefix=little_prefix,
        parameters=[os.path.join(config_dir, "ros2_controllers.yaml")],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
        output="screen",
    )

    spawner_nodes = [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "-c", "/controller_manager"],
            output="screen",
        )
        for name in (
            "joint_state_broadcaster",
            "virtual_arm_controller",
            "virtual_gripper_controller",
        )
    ]

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=[
            "-d",
            PathJoinSubstitution(
                [FindPackageShare("umeonigiri_moveit_config"), "config", "moveit.rviz"]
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
        package="umeonigiri_moveit_config",
        executable="arm_serial_bridge.py",
        name="arm_serial_bridge",
        prefix=little_prefix,
        output="screen",
        parameters=[{"control_rate_hz": 50.0}],
    )

    control_nodes = [serial_bridge_node] if use_serial else [ros2_control_node, *spawner_nodes]

    return [
        SetEnvironmentVariable("OMP_NUM_THREADS", "2"),
        SetEnvironmentVariable("OPENBLAS_NUM_THREADS", "2"),
        static_tf_node,
        robot_state_publisher_node,
        move_group_node,
        *control_nodes,
        rviz_node,
    ]


def generate_launch_description():
    is_arm64 = platform.machine().lower() in ("aarch64", "arm64")
    urdf_arg = DeclareLaunchArgument(
        "urdf_file",
        default_value="virtual_arm.urdf.xacro",
        description=(
            "umeonigiri_description/urdf/ 内の URDF ファイル名。"
            "実機 URDF に差し替えるときはこの引数だけ変更する。"
        ),
    )
    base_link_arg = DeclareLaunchArgument(
        "base_link",
        default_value="virtual_arm_base_link",
        description="world に固定する URDF のルートリンク名",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false" if is_arm64 else "true",
        description="RViz を起動するか（aarch64 では既定 false で CPU 負荷を抑制）",
    )
    affinity_arg = DeclareLaunchArgument(
        "rk3588_affinity",
        default_value="true" if is_arm64 else "false",
        description="RK3588 big.LITTLE コア割当（A76=4-7: move_group, A55=0-3: control/TF）",
    )

    serial_arg = DeclareLaunchArgument(
        "use_serial_bridge",
        default_value="false",
        description="true で仮想 ros2_control の代わりに ESP32 向け 50Hz ブリッジを起動",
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
