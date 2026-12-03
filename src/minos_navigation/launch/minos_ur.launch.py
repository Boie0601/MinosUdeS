from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration('robot_ip')

    dashboard = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_robot_driver'),
                'launch',
                'ur_dashboard_client.launch.py',
            ])
        ),
        launch_arguments={'robot_ip': robot_ip}.items(),
    )

    rtde = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_rtde_publisher'),
                'launch',
                'rtde_publisher.launch.xml',
            ])
        ),
        launch_arguments={
            'robot_ip': robot_ip,
            # 64 = DONE, 65 = échec DROP, 66 = échec PICK.
            'output_recipe': (
                '["output_bit_register_64", '
                '"output_bit_register_65", '
                '"output_bit_register_66", '
                '"timestamp"]'
            ),
            'rtde_frequency': '50',
        }.items(),
    )

    done_publisher = Node(
        package='minos_navigation',
        executable='ur_publisher',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='10.71.30.63'),
        dashboard,
        rtde,
        done_publisher,
    ])