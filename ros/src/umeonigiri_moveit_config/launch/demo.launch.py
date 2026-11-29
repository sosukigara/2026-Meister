import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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

    moveit_config = (
        MoveItConfigsBuilder("virtual_arm", package_name="umeonigiri_moveit_config")
        .robot_description(file_path=urdf_path)
        .robot_description_semantic(file_path="config/virtual_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    base_link = LaunchConfiguration("base_link").perform(context)
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "world", base_link],
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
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

    return [
        static_tf_node,
        robot_state_publisher_node,
        move_group_node,
        ros2_control_node,
        *spawner_nodes,
        rviz_node,
    ]


def generate_launch_description():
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
        "use_rviz", default_value="true", description="RViz を起動するか"
    )

    return LaunchDescription(
        [urdf_arg, base_link_arg, use_rviz_arg, OpaqueFunction(function=launch_setup)]
    )
