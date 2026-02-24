import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ros_gz_bridge.actions import RosGzBridge
from ros_gz_sim.actions import GzServer


def generate_launch_description():
    pkg_share = get_package_share_directory("minos_simulation_nav2")

    # Resolve model:// by adding the parent "share" folder into GZ_SIM_RESOURCE_PATH
    share_parent = os.path.dirname(pkg_share)

    # Paths
    model_path = os.path.join(pkg_share, "description", "minos_urdf", "robot.urdf")
    rviz_config = os.path.join(pkg_share, "rviz", "config.rviz")
    world_path = os.path.join(pkg_share, "world", "office.sdf")
    bridge_config = os.path.join(pkg_share, "config", "bridge_config.yaml")

    # SLAM/Nav2/EKF configs
    slam_params = os.path.join(pkg_share, "config", "slam_toolbox_params.yaml")
    nav2_params_yaml = os.path.join(pkg_share, "config", "nav2_params.yaml")
    ekf_yaml = os.path.join(pkg_share, "config", "ekf.yaml")

    # ros_gz spawn include
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    gz_spawn_model_launch = os.path.join(
        ros_gz_sim_share, "launch", "gz_spawn_model.launch.py"
    )

    # Launch args
    use_sim_time = LaunchConfiguration("use_sim_time")
    model = LaunchConfiguration("model")
    rvizconfig = LaunchConfiguration("rvizconfig")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    bringup_delay = LaunchConfiguration("bringup_delay")

    # Robot State Publisher
    robot_description = ParameterValue(
        Command(["xacro", " ", model]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    # Joint State Publisher
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    # RViz (optional)
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rvizconfig],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
        condition=IfCondition(rviz),
    )

    # Gazebo Server (composed)
    gz_server = GzServer(
        world_sdf_file=world_path,
        container_name="ros_gz_container",
        create_own_container="True",
        use_composition="True",
    )

    # Gazebo GUI client (optional)
    gz_gui = ExecuteProcess(
        cmd=["gz", "sim", "-g"],
        output="screen",
        condition=IfCondition(gui),
    )

    # ROS <-> GZ Bridge
    ros_gz_bridge = RosGzBridge(
        bridge_name="ros_gz_bridge",
        config_file=bridge_config,
        container_name="ros_gz_container",
        create_own_container="False",
        use_composition="True",
        extra_bridge_params=[{"use_sim_time": use_sim_time}],
    )

    # Spawn robot model
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_spawn_model_launch),
        launch_arguments={
            "world": "office",
            "topic": "/robot_description",
            "entity_name": "minos",
            "z": "0.65",
        }.items(),
    )

    # EKF
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            ekf_yaml,
            {"use_sim_time": use_sim_time},
        ],
    )

    # SLAM Toolbox
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[
            slam_params,
            {"use_sim_time": use_sim_time},
            {"base_frame": "base_footprint", "odom_frame": "odom", "map_frame": "map"},
        ],
    )

    # Lifecycle for SLAM
    # NOTE: Use wall-time for lifecycle manager to avoid sim-time startup jumps breaking heartbeat.
    slam_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "bond_timeout": 0.0,
                "bond_heartbeat_period": 0.0,
                "node_names": ["slam_toolbox"],
            }
        ],
    )

    # Nav2 Navigation (PASS YAML DIRECTLY — no RewrittenYaml)
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params_yaml,
            "autostart": "true",
            "use_collision_monitor": "false",
        }.items(),
    )

    # Delay SLAM + Nav2 bringup to let TF settle
    slam_delayed = TimerAction(
        period=bringup_delay,
        actions=[slam_toolbox, slam_lifecycle_manager],
    )

    nav2_delayed = TimerAction(
        period=bringup_delay,
        actions=[nav2_navigation],
    )

    # Apply Gazebo resource path
    existing_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    paths = [p for p in [existing_gz_path, share_parent] if p]
    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join(paths),
    )

    return LaunchDescription(
        [
            set_gz_resource_path,
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="True",
                description="Enable simulation clock",
            ),
            DeclareLaunchArgument(
                "model",
                default_value=model_path,
                description="Absolute path to robot model file",
            ),
            DeclareLaunchArgument(
                "rvizconfig",
                default_value=rviz_config,
                description="Absolute path to RViz config",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="True",
                description="Start Gazebo GUI client (gz sim -g). Disable in VM for stability.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="True",
                description="Start RViz (disable in VM if shaders crash).",
            ),
            DeclareLaunchArgument(
                "bringup_delay",
                default_value="5.0",
                description="Seconds to delay SLAM + Nav2 bringup so TF/clock can stabilize.",
            ),
            gz_gui,
            # Core sim + robot
            robot_state_publisher,
            joint_state_publisher,
            rviz2,
            gz_server,
            ros_gz_bridge,
            spawn_robot,
            # EKF before SLAM/Nav2
            ekf_node,
            # Delayed stacks
            slam_delayed,
            nav2_delayed,
        ]
    )
