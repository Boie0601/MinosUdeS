import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    config = LaunchConfiguration('config')

    default_config = os.path.join(
        get_package_share_directory('minos_bringup'), 'config', 'twist_mux.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('config', default_value=default_config),

        # Sources (/cmd_vel_teleop, /cmd_vel_nav_safe, ...) -> /cmd_vel -> PLC
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel_out', '/cmd_vel')],
        ),
    ])
