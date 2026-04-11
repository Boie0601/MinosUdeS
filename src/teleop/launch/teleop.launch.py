import os

from ament_index_python.packages import get_package_share_directory


from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch.actions import ExecuteProcess



def generate_launch_description():

    package_name = 'teleop'

    joystick = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','joystick.launch.py'
                )]), launch_arguments={'use_sim_time': 'true'}.items()
    )

    twist_mux_params = os.path.join(get_package_share_directory(package_name),'config','twist_mux.yaml')
    twist_mux = Node(
            package="twist_mux",
            executable="twist_mux",
            parameters=[twist_mux_params, {'use_sim_time': True}],
            remappings=[('/cmd_vel_out','/cmd_vel')]
        )
    
    teleop_signal = ExecuteProcess(
    cmd=[
        'ros2', 'topic', 'pub', 
        '--once', 
        '--qos-durability', 'transient_local', # <--- AJOUTE CECI
        '/teleop_active', 
        'std_msgs/msg/Bool', 
        '{data: true}'
    ],
    output='screen'
)


    return LaunchDescription([
        joystick,
        twist_mux,
        teleop_signal,
    ])
