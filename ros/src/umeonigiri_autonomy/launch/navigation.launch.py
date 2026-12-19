import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    pkg_nav = get_package_share_directory('umeonigiri_autonomy')
    nav2_params_file = os.path.join(pkg_nav, 'config', 'mapping_nav_params.yaml')
    bt_xml_file = os.path.join(pkg_nav, 'config', 'bt_precision_replan.xml')
    bt_through_xml_file = os.path.join(pkg_nav, 'config', 'bt_through_poses_precision.xml')
    default_map = os.path.join(pkg_nav, 'maps', 'nav_world.yaml')
    mppi_overlay = os.path.join(pkg_nav, 'config', 'mppi_overlay.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_yaml = LaunchConfiguration('map', default=default_map)

    def build_nav2_stack(context):
        controller = context.launch_configurations.get('controller', 'rpp')
        use_smoother = context.launch_configurations.get('use_smoother_path', 'true').lower() == 'true'
        overlay = context.launch_configurations.get('nav_overlay', '')
        sim_time_bool = context.launch_configurations.get('use_sim_time', 'true').lower() == 'true'
        map_path = context.launch_configurations.get('map', default_map)

        sim_override = {'use_sim_time': sim_time_bool}
        ctrl_params = [nav2_params_file] + ([mppi_overlay] if controller == 'mppi' else []) + [sim_override]
        ctrl_remaps = [('cmd_vel', 'cmd_vel_nav')] if use_smoother else []
        smoother_params = [nav2_params_file] + ([overlay] if overlay else []) + [sim_override]
        smoother_remaps = (
            [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')] if use_smoother else []
        )
        intra = [{'use_intra_process_comms': True}]

        # Run Nav2 servers in a single multithreaded component container to cut DDS/process overhead.
        nav2_container = ComposableNodeContainer(
            name='nav2_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            parameters=[nav2_params_file, sim_override],
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='nav2_controller',
                    plugin='nav2_controller::ControllerServer',
                    name='controller_server',
                    parameters=ctrl_params,
                    remappings=ctrl_remaps,
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_planner',
                    plugin='nav2_planner::PlannerServer',
                    name='planner_server',
                    parameters=[nav2_params_file, sim_override],
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_bt_navigator',
                    plugin='nav2_bt_navigator::BtNavigator',
                    name='bt_navigator',
                    parameters=[nav2_params_file, {
                        'default_nav_to_pose_bt_xml': bt_xml_file,
                        'default_nav_through_poses_bt_xml': bt_through_xml_file,
                        'use_sim_time': sim_time_bool,
                    }],
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_velocity_smoother',
                    plugin='nav2_velocity_smoother::VelocitySmoother',
                    name='velocity_smoother',
                    parameters=smoother_params,
                    remappings=smoother_remaps,
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_lifecycle_manager',
                    plugin='nav2_lifecycle_manager::LifecycleManager',
                    name='lifecycle_manager_navigation',
                    parameters=[{
                        'use_sim_time': sim_time_bool,
                        'autostart': True,
                        'bond_timeout': 10.0,
                        'node_names': [
                            'controller_server',
                            'planner_server',
                            'behavior_server',
                            'bt_navigator',
                            'velocity_smoother',
                            'map_saver',
                        ],
                    }],
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_map_server',
                    plugin='nav2_map_server::MapServer',
                    name='map_server',
                    parameters=[nav2_params_file, {'yaml_filename': map_path,
                                                   'use_sim_time': sim_time_bool}],
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_amcl',
                    plugin='nav2_amcl::AmclNode',
                    name='amcl',
                    parameters=[nav2_params_file, {'use_sim_time': sim_time_bool}],
                    extra_arguments=intra,
                ),
                ComposableNode(
                    package='nav2_map_server',
                    plugin='nav2_map_server::MapSaver',
                    name='map_saver',
                    parameters=[{
                        'use_sim_time': sim_time_bool,
                        'save_map_timeout': 30.0,
                        'map_subscribe_transient_local': True,
                    }],
                    extra_arguments=intra,
                ),
            ],
        )

        # nav2_behaviors does not export a component plugin in Jazzy; keep standalone.
        behavior_server = Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params_file, sim_override],
            remappings=ctrl_remaps,
        )
        return [nav2_container, behavior_server]

    # Single-owner map->odom switcher.
    nav_mode_manager = Node(
        package='umeonigiri_autonomy', executable='nav_mode_manager',
        name='nav_mode_manager', output='screen',
        parameters=[{'slam_node': '/slam_toolbox',
                     'map_server_node': '/map_server',
                     'amcl_node': '/amcl',
                     'initial_mode': 'mapping',
                     'use_sim_time': use_sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('controller', default_value='rpp'),
        DeclareLaunchArgument('nav_overlay', default_value='',
                              description='走行計測用の velocity_smoother 上書き yaml (空なら既定)'),
        DeclareLaunchArgument('use_smoother_path', default_value='true',
                              description='controller -> smoother -> /cmd_vel の経路を使う'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='保存地図モードで使う map yaml'),
        OpaqueFunction(function=build_nav2_stack),
        nav_mode_manager,
    ])
