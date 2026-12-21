import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_description = get_package_share_directory('umeonigiri_description')
    
    xacro_file = os.path.join(pkg_description, 'urdf', 'robot.urdf.xacro')
    
    # Sensor profile; use 'lite' under llvmpipe software rendering.
    sensor_profile = LaunchConfiguration('sensor_profile', default='full')
    with_arm = LaunchConfiguration('with_arm', default='false')
    use_gazebo = LaunchConfiguration('use_gazebo', default='true')
    attach_to_chassis = LaunchConfiguration('attach_to_chassis', default='true')
    # Empty string uses Xacro defaults.
    arm_camera_rate = LaunchConfiguration('arm_camera_rate', default='10')
    arm_camera_width = LaunchConfiguration('arm_camera_width', default='640')
    arm_camera_height = LaunchConfiguration('arm_camera_height', default='360')
    base_camera_rate = LaunchConfiguration('base_camera_rate', default='')

    robot_description_config = Command(
        ['xacro ', xacro_file, ' sensor_profile:=', sensor_profile,
         ' with_arm:=', with_arm,
         ' use_gazebo:=', use_gazebo,
         ' attach_to_chassis:=', attach_to_chassis,
         ' arm_camera_rate:=', arm_camera_rate,
         ' arm_camera_width:=', arm_camera_width,
         ' arm_camera_height:=', arm_camera_height,
         ' base_camera_rate:=', base_camera_rate])

    params = {
        'robot_description': ParameterValue(robot_description_config, value_type=str),
        'use_sim_time': LaunchConfiguration('use_sim_time', default='true'),
    }

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument('sensor_profile', default_value='full',
                              description='full=640点/10Hz, lite=360点/5Hz (ソフトウェア描画向け)'),
        DeclareLaunchArgument('with_arm', default_value='false',
                              description='機体前面に4-DOF手先カメラ付きアームを統合するか'),
        DeclareLaunchArgument('use_gazebo', default_value='true',
                              description='Gazebo プラグインを有効にするか'),
        DeclareLaunchArgument('attach_to_chassis', default_value='true',
                              description='virtual_arm を base_link に接続するか'),
        DeclareLaunchArgument('arm_camera_rate', default_value='10',
                              description='手先カメラの gz update_rate'),
        DeclareLaunchArgument('arm_camera_width', default_value='640',
                              description='手先カメラの幅'),
        DeclareLaunchArgument('arm_camera_height', default_value='360',
                              description='手先カメラの高さ'),
        DeclareLaunchArgument('base_camera_rate', default_value='',
                              description='base カメラの update_rate。空なら sensor_profile の既定値'),
        node_robot_state_publisher
    ])
