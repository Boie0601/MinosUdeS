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
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
)
from launch_ros.actions import Node

try:
    from launch_ros.parameter_descriptions import ParameterValue

    USE_PARAM_VALUE = True
except Exception:
    USE_PARAM_VALUE = False


def generate_launch_description():
    # --- Resolve package share dirs ---
    share_pkg = get_package_share_directory(
        "minos_application"
    )  # .../share/minos_application
    share_parent = os.path.dirname(share_pkg)  # .../share

    # Make GZ resolve model://minos_application/... by putting our paths first
    set_gz_resource = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            TextSubstitution(text=share_parent),
            TextSubstitution(text=":"),
            TextSubstitution(text=share_pkg),
            TextSubstitution(text=":"),
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
        ],
    )

    # --- World args ---
    world_arg = DeclareLaunchArgument(
        "world",
        default_value="-r -v 3 empty.sdf",  # GUI + verbose (paused by default) -v 3 -r empty.sdf' for headless+unpaused)
        description="Gazebo args/world (e.g. 'empty.sdf', '-v 3 empty.sdf', or '-v 3 -r empty.sdf' for headless+unpaused)",
    )
    world_name_arg = DeclareLaunchArgument(
        "world_name",
        default_value="empty",
        description="Gazebo world name (used to address /world/<name>/control)",
    )
    world = LaunchConfiguration("world")
    world_name = LaunchConfiguration("world_name")

    # Optional: RViz toggles
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="Launch RViz (true/false)."
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=str(os.path.join(share_pkg, "rviz", "minos_simul.rviz")),
        description="Path to RViz config file.",
    )
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    # Start Gazebo
    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={"gz_args": world}.items(),
    )

    # Build robot_description with sim:=true (omit --inorder to avoid stderr warning)
    model_path = os.path.join(
        share_pkg, "description", "minos_urdf", "minos_robot.xacro"
    )
    robot_description_cmd = Command(
        [
            TextSubstitution(text="xacro "),
            TextSubstitution(text=model_path),
            TextSubstitution(text=" "),
            TextSubstitution(text="sim:="),
            TextSubstitution(text="true"),
        ]
    )

    robot_description_param = (
        {"robot_description": ParameterValue(robot_description_cmd, value_type=str)}
        if USE_PARAM_VALUE
        else {"robot_description": robot_description_cmd}
    )

    # Add near other Nodes in bringup_minos_SIMUL.launch.py
    # joint_state_publisher must see the same robot_description to publish joint states
    js_pub = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[
            {"use_sim_time": False},  # <-- publish on wall time so it always ticks
            {"rate": 30.0},  # publish at ~30 Hz
            {
                "publish_default_positions": True
            },  # publish zeros for all non-fixed joints
            robot_description_param,  # same URDF as RSP
        ],
        output="screen",
    )

    # Publish robot_description (use sim time)
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"use_sim_time": True}, robot_description_param],
        output="screen",
    )

    # Spawn the model into Gazebo from /robot_description
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "minos",
            "-topic",
            "robot_description",
            "-allow_renaming",
            "true",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "1.0",  # <-- spawn 1 meter higher
        ],
        output="screen",
    )

    # Bridges between ROS 2 and Gazebo
    bridges = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            # Clock
            "/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock",
            # DiffDrive IO
            "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry",
            # TF from GZ (odom->base_footprint). RSP publishes link tree.
            "/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V",
            # Lidar
            "/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan",
            # IMU
            "/demo/imu@sensor_msgs/msg/Imu@gz.msgs.IMU",
            # RGBD camera (adjust if needed)
            "/depth_camera/image@sensor_msgs/msg/Image@gz.msgs.Image",
            "/depth_camera/depth_image@sensor_msgs/msg/Image@gz.msgs.Image",
            "/depth_camera/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked",
        ],
    )

    # Auto-unpause the world after Gazebo has started (keep for GUI starts)
    unpause = TimerAction(
        period=2.0,  # give GZ a moment to start
        actions=[
            ExecuteProcess(
                cmd=[
                    "gz",
                    "service",
                    "-s",
                    TextSubstitution(text="/world/"),
                    world_name,
                    TextSubstitution(text="/control"),
                    "--reqtype",
                    "gz.msgs.WorldControl",
                    "--req",
                    "pause: false",
                ],
                output="screen",
            )
        ],
    )

    # RViz (optional)
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(rviz),
        arguments=[
            "-d",
            rviz_config,
        ],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            world_arg,
            world_name_arg,
            rviz_arg,
            rviz_config_arg,
            set_gz_resource,
            gz_launch,
            js_pub,
            rsp,
            spawn,
            bridges,
            unpause,  # comment out if you launch with -r (headless + unpaused)
            rviz2,
        ]
    )
