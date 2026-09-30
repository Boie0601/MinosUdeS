from importlib.resources import files

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    use_joint_state_publisher = LaunchConfiguration(
        'use_joint_state_publisher'
    )

    # Locate the Xacro file inside the minos_description Python package.
    robot_file = files('minos_description').joinpath(
        'description',
        'minos_urdf',
        'robot.urdf.xacro'
    )

    if not robot_file.is_file():
        raise FileNotFoundError(
            f'Robot Xacro file was not found: {robot_file}'
        )

    # Expand the Xacro properties and expressions before sending the
    # robot description to robot_state_publisher.
    robot_description = ParameterValue(
        Command([
            'xacro ',
            str(robot_file),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the simulation clock'
        ),

        DeclareLaunchArgument(
            'use_joint_state_publisher',
            default_value='true',
            description=(
                'Launch joint_state_publisher. Set to false if another '
                'node already publishes the /joint_states topic.'
            )
        ),

        # Publishes default positions for the two continuous wheel joints.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                }
            ],
            condition=IfCondition(
                use_joint_state_publisher
            ),
        ),

        # Publishes all fixed and movable transforms from the robot model.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'robot_description': robot_description,
                    'use_sim_time': use_sim_time,
                }
            ],
        ),
    ])
