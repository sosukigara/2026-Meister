import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Do not set 'name': __node:= remapping would overwrite all 3 nodes in this process.
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    node_prefix = LaunchConfiguration('node_prefix')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument(
            'node_prefix', default_value='',
            description='プロセス起動プレフィックス（RK3588 小コア隔離時は taskset -c 0-3）'),
        Node(
            package='umeonigiri_webnav',
            executable='umeonigiri_webnav_server',
            prefix=node_prefix,
            additional_env={
                'OMP_NUM_THREADS': '1',
                'OPENBLAS_NUM_THREADS': '1',
            },
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                # Writable directory outside install/ so clean builds never delete user maps.
                'maps_dir': os.environ.get(
                    'MEISTER_MAPS_DIR',
                    os.path.join(os.path.expanduser('~'), '.local', 'share',
                                 'meister', 'maps')),
                'builtin_maps_dir': os.path.join(
                    get_package_share_directory('umeonigiri_autonomy'), 'maps'),
                'world': world,
            }],
        ),
    ])
