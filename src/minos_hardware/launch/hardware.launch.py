from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='minos_hardware',
            executable='plc_com',
            name='plc_com',
            output='screen',

            # # TODO: YO IL MANQUE LA STATE MACHINE!!

            # # Keep the proven PLC node interface unchanged:
            # # plc_com subscribes internally to /cmd_vel_state_mach.
            # # The new stack publishes /cmd_vel, so adapt only at launch time.
            # remappings=[
            #     ('/cmd_vel_state_mach', '/cmd_vel'),
            # ],
        ),

        Node(
            package="minos_hardware",
            executable="state_machine",
            name="state_machine",
            output="screen",
            parameters=[{"use_sim_time": False}],
        ),

        Node(
            package='minos_hardware',
            executable='motor_to_odom',
            name='motor_to_odom',
            output='screen',
            parameters=[{
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
            }],
        ),
    ])
