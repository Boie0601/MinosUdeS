from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def tf_pub_node(from_tf:str, target_tf:str, pos=['0', '0', '0'], orientation=['0','0','0']):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=from_tf + '_to_' + target_tf,
        arguments= pos + orientation + [from_tf] + [target_tf],
    )

def generate_launch_description():
    return LaunchDescription([
        tf_pub_node(
            from_tf='base_link',
            target_tf='imu_link',
            pos=['0', '0', '0.62'],
        ),
    ])
