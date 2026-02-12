import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('minos_simulation_nav2')

    # Paths
    rviz_config = os.path.join(pkg_share, 'rviz', 'config.rviz')
    slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')
    nav2_params_yaml = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # Launch args
    use_sim_time = LaunchConfiguration('use_sim_time')
    rvizconfig = LaunchConfiguration('rvizconfig')
    rviz = LaunchConfiguration('rviz')
    bringup_delay = LaunchConfiguration('bringup_delay')

    # RViz (optional)
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rvizconfig],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(rviz),
    )

    # SLAM Toolbox
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params,
            {'use_sim_time': use_sim_time},
            {'base_frame': 'base_footprint', 'odom_frame': 'odom', 'map_frame': 'map'},
        ],
    )

    # Lifecycle for SLAM
    # NOTE: Use wall-time for lifecycle manager to avoid sim-time startup jumps breaking heartbeat.
    slam_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'bond_timeout': 120.0,
            'node_names': ['slam_toolbox'],
        }],
    )

    # Nav2 Navigation
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_yaml,
            'autostart': 'true',
            'use_collision_monitor': 'false',
        }.items(),
    )

    # Delay SLAM + Nav2 bringup to let /clock + TF settle (run sim.launch.py first)
    slam_delayed = TimerAction(period=bringup_delay, actions=[slam_toolbox, slam_lifecycle_manager])
    nav2_delayed = TimerAction(period=bringup_delay, actions=[nav2_navigation])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='True',
            description='Enable simulation clock',
        ),
        DeclareLaunchArgument(
            'rvizconfig',
            default_value=rviz_config,
            description='Absolute path to RViz config',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='True',
            description='Start RViz (disable in VM if shaders crash).',
        ),
        DeclareLaunchArgument(
            'bringup_delay',
            default_value='3.0',
            description='Seconds to delay SLAM + Nav2 bringup so TF/clock can stabilize.',
        ),
        rviz2,
        slam_delayed,
        nav2_delayed,
    ])
