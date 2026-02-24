import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ros_gz_bridge.actions import RosGzBridge
from ros_gz_sim.actions import GzServer


def generate_launch_description():
    pkg_share = get_package_share_directory("minos_simulation_nav2")

    # World path: <pkg>/world/<world>.sdf  (e.g., "office.sdf")
    world_path = PathJoinSubstitution(
        [
            pkg_share,
            "world",
            [LaunchConfiguration("world"), TextSubstitution(text=".sdf")],
        ]
    )

    # ros_gz_sim's spawn launcher
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    gz_spawn_model_launch_source = os.path.join(
        ros_gz_sim_share, "launch", "gz_spawn_model.launch.py"
    )

    default_model_path = os.path.join(
        pkg_share, "description", "minos_urdf", "robot.urdf"
    )
    default_rviz_config_path = os.path.join(pkg_share, "rviz", "config.rviz")
    bridge_config_path = os.path.join(pkg_share, "config", "bridge_config.yaml")

    # ---- robot_state_publisher ----
    # Render the model with xacro (works for .urdf that contains xacro tags, too)

    # ---- robot_state_publisher ----
    xacro_exe = FindExecutable(name="xacro")

    robot_description = ParameterValue(
        Command(
            [
                xacro_exe,
                " ",  # <-- explicit space again
                LaunchConfiguration("model"),
            ]
        ),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        output="screen",
    )

    # Add share parent to Gazebo resource path (so model:// and package:// resolve)
    share_parent = os.path.dirname(pkg_share)
    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join(
            [
                os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
                share_parent,
            ]
        ),
    )

    # ---- Gazebo server + GUI ----
    gz_server = GzServer(
        world_sdf_file=world_path,
        container_name="ros_gz_container",
        create_own_container="True",
        use_composition="True",
    )

    # Open the GUI client (optional but handy)
    gui = ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen")

    # ---- ROS ↔︎ Gazebo bridge ----
    ros_gz_bridge = RosGzBridge(
        bridge_name="ros_gz_bridge",
        config_file=bridge_config_path,
        container_name="ros_gz_container",
        create_own_container="False",
        use_composition="True",
    )

    # ---- Spawn the robot from /robot_description ----
    spawn_entity = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_spawn_model_launch_source),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "topic": "/robot_description",
            "entity_name": "minos",
            "z": "0.65",
        }.items(),
    )

    # ---- (Optional) Robot Localization EKF ----
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(pkg_share, "config", "ekf.yaml"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    return LaunchDescription(
        [
            # Arguments
            DeclareLaunchArgument(
                name="use_sim_time",
                default_value="True",
                description="Use simulation time from /clock",
            ),
            DeclareLaunchArgument(
                name="model",
                default_value=default_model_path,
                description="Absolute path to robot model (URDF/Xacro)",
            ),
            DeclareLaunchArgument(
                name="rvizconfig",
                default_value=default_rviz_config_path,
                description="Absolute path to RViz config",
            ),
            DeclareLaunchArgument(
                name="world",
                default_value="office",
                description="Name of the world (without .sdf)",
            ),
            # Order matters: set search path → start RSP → server/bridge → spawn
            set_gz_resource_path,
            robot_state_publisher_node,
            gz_server,
            gui,
            ros_gz_bridge,
            spawn_entity,
            # ekf_node,
        ]
    )
