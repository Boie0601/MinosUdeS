from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Launch arguments
    use_rtabmap = LaunchConfiguration('use_rtabmap')
    use_rviz = LaunchConfiguration('use_rviz')

    # Package paths
    minos_sim_pkg = get_package_share_directory('minos_simulation_nav2')
    minos_nav_pkg = get_package_share_directory('minos_navigation')
    slam_toolbox_pkg = get_package_share_directory('slam_toolbox')
    rtabmap_pkg = get_package_share_directory('rtabmap_launch')

    # Existing launch files
    display_launch = os.path.join(minos_sim_pkg, 'launch', 'display.launch.py')
    navigation_launch = os.path.join(minos_nav_pkg, 'launch', 'navigation.launch.py')
    rviz_launch = os.path.join(minos_nav_pkg, 'launch', 'rviz.launch.py')
    slam_launch = os.path.join(slam_toolbox_pkg, 'launch', 'online_async_launch.py')
    rtabmap_launch = os.path.join(rtabmap_pkg, 'launch', 'rtabmap.launch.py')

    return LaunchDescription([

        # Arguments
        DeclareLaunchArgument(
            'use_rtabmap',
            default_value='false',
            description='If true, launch RTAB-Map instead of slam_toolbox'
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='If true, launch RViz'
        ),

        # 1) Robot / simulation / display
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(display_launch)
        ),

        # 2) Mapping / SLAM
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            condition=UnlessCondition(use_rtabmap)
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rtabmap_launch),
            condition=IfCondition(use_rtabmap)
        ),

        # 3) Navigation
        # Small delay is often helpful so TF / sensors / SLAM are ready first
        TimerAction(
            period=2.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(navigation_launch)
                )
            ]
        ),

        # 4) RViz
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rviz_launch),
            condition=IfCondition(use_rviz)
        ),
    ])
