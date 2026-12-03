import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Modèle du robot pour le vrai robot : robot_state_publisher publie
# /robot_description et les TF fixes (base_footprint -> base_link -> capteurs).
# Appelé par minos_bringup/robot.launch.py.

def generate_launch_description():
    pkg = get_package_share_directory('minos_description')
    model = LaunchConfiguration('model')
    use_sim_time = LaunchConfiguration('use_sim_time')
    description = ParameterValue(Command(['xacro ', model]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('model', default_value=os.path.join(pkg, 'description', 'minos_urdf', 'robot.urdf.xacro')),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description, 'use_sim_time': use_sim_time}]),
    ])
