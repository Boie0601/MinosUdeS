import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node

try:
    from launch_ros.parameter_descriptions import ParameterValue

    USE_PARAM_VALUE = True
except Exception:
    USE_PARAM_VALUE = False


def generate_launch_description():
    pkg_share = get_package_share_directory("minos_application")

    model_path = os.path.join(
        pkg_share, "description", "minos_urdf", "minos_robot.xacro"
    )
    controllers_yaml = os.path.join(pkg_share, "config", "controllers.yaml")

    sim_arg = DeclareLaunchArgument(
        "sim",
        default_value="false",
        description="Use simulation extras (false for real robot)",
    )

    # NEW: add RViz toggles
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz (true/false).",
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=os.path.join(pkg_share, "rviz", "minos.rviz"),
        description="Path to RViz config file.",
    )
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    robot_description_cmd = Command(
        [
            TextSubstitution(text="xacro "),
            TextSubstitution(text=model_path),
            TextSubstitution(text=" "),
            TextSubstitution(text="sim:="),
            LaunchConfiguration("sim"),
        ]
    )

    if USE_PARAM_VALUE:
        robot_description_param = {
            "robot_description": ParameterValue(robot_description_cmd, value_type=str)
        }
    else:
        robot_description_param = {"robot_description": robot_description_cmd}

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"use_sim_time": False}, robot_description_param],
        output="screen",
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"use_sim_time": False}, robot_description_param, controllers_yaml],
        output="screen",
    )

    jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    diff = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_cont", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # NEW: RViz node (optional)
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(rviz),
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": False}],
    )

    robot_localization_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(pkg_share, "config/ekf.yaml"),
            {"use_sim_time": False},
        ],
    )

    return LaunchDescription(
        [
            sim_arg,
            rviz_arg,
            rviz_config_arg,  # NEW
            rsp,
            # control_node,
            # jsb,
            # diff,
            rviz2,  # NEW
            # robot_localization_node,
        ]
    )
