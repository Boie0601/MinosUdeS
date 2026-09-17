""" 
Launch file pour les noeuds d'EKF de Robot Localization
"""
from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory("estimation_module")
    ekf_yaml = os.path.join(pkg, "config", "ekf.yaml")
    # ekf_yaml = os.path.join("home", "vboxuser", "Minos", "src", "estimation_module", "config", "ekf.yaml")
    
    return LaunchDescription(
        [
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[ekf_yaml],
            ),
        ]
    )