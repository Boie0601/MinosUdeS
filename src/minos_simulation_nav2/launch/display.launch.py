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

    # This is the key: Gazebo resolves model://<name>/... by searching folders
    # that contain <name> as a subfolder.
    # pkg_share = .../install/.../share/minos_simulation_nav2
    # share_parent = .../install/.../share

    world_filename = [LaunchConfiguration("world"), TextSubstitution(text=".sdf")]

    world_path = PathJoinSubstitution(
        [
            pkg_share,
            "world",
            [LaunchConfiguration("world"), TextSubstitution(text=".sdf")],
        ]
    )

    share_parent = os.path.dirname(pkg_share)

    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    gz_spawn_model_launch_source = os.path.join(
        ros_gz_sim_share, "launch", "gz_spawn_model.launch.py"
    )

    default_model_path = os.path.join(
        pkg_share, "description", "minos_urdf", "robot.urdf"
    )

    default_rviz_config_path = os.path.join(pkg_share, "rviz", "config.rviz")
    # world_path = LaunchConfiguration("world")
    bridge_config_path = os.path.join(pkg_share, "config", "bridge_config.yaml")

    robot_description = ParameterValue(
        Command(["xacro", " ", LaunchConfiguration("model")]), value_type=str
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    # robot_state_publisher_node = Node(
    #     package="robot_state_publisher",
    #     executable="robot_state_publisher",
    #     parameters=[
    #         # Use xacro to expand ${...} and xacro:property
    #         {
    #             "robot_description": Command(
    #                 ["xacro", " ", LaunchConfiguration("model")]
    #             )
    #         },
    #         {"use_sim_time": LaunchConfiguration("use_sim_time")},
    #     ],
    # )

    robot_description = ParameterValue(
        Command(["xacro", " ", LaunchConfiguration("model")]), value_type=str
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    # robot_state_publisher_node = Node(
    #     package="robot_state_publisher",
    #     executable="robot_state_publisher",
    #     parameters=[
    #         # Use xacro to expand ${...} and xacro:property
    #         {
    #             "robot_description": Command(
    #                 ["xacro", " ", LaunchConfiguration("model")]
    #             )
    #         },
    #         {"use_sim_time": LaunchConfiguration("use_sim_time")},
    #     ],
    # )

    # IMPORTANT: Actually set the env var Gazebo uses for model:// resolution
    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join(
            [
                os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
                share_parent,
            ]
        ),
    )

    # rviz_node = Node(
    #     package="rviz2",
    #     executable="rviz2",
    #     name="rviz2",
    #     output="screen",
    #     arguments=["-d", LaunchConfiguration("rvizconfig")],
    # )

    gz_server = GzServer(
        world_sdf_file=world_path,
        container_name="ros_gz_container",
        create_own_container="True",
        use_composition="True",
    )

    ros_gz_bridge = RosGzBridge(
        bridge_name="ros_gz_bridge",
        config_file=bridge_config_path,
        container_name="ros_gz_container",
        create_own_container="False",
        use_composition="True",
    )

    spawn_entity = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_spawn_model_launch_source),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "topic": "/robot_description",
            "entity_name": "minos",
            "x": "1.0",
            "y": "-0.5",
            "z": "0.65",
            "yaw": "0.0",

        }.items(),
    )

    # joint_state_publisher_node = Node(
    #     package="joint_state_publisher",
    #     executable="joint_state_publisher",
    #     name="joint_state_publisher",
    # )

    robot_localization_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(pkg_share, "config/ekf.yaml"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    return LaunchDescription(
        [
            set_gz_resource_path,  # <-- MUST be included to take effect
            DeclareLaunchArgument(
                name="use_sim_time",
                default_value="True",
                description="Flag to enable use_sim_time",
            ),
            DeclareLaunchArgument(
                name="model",
                default_value=default_model_path,
                description="Absolute path to robot model file",
            ),
            DeclareLaunchArgument(
                name="rvizconfig",
                default_value=default_rviz_config_path,
                description="Absolute path to rviz config file",
            ),
            DeclareLaunchArgument(
                name="world",
                default_value="office",
                description="Name of the world (without .sdf)",
            ),
            # DeclareLaunchArgument(
            #    name="world_name",
            #    default_value="office",
            #    description="Name of the world for spawning entities",
            # ),
            # Optional: GUI client (see note below)
            ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen"),
            robot_state_publisher_node,
            # rviz_node,
            gz_server,
            ros_gz_bridge,
            spawn_entity,
            # joint_state_publisher_node,
            robot_localization_node,
        ]
    )
