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


# Simulation Gazebo du robot : monde, modèle du robot et pont ROS <-> Gazebo.
# Appelé par minos_bringup/sim.launch.py.


def generate_launch_description():
    pkg_share = get_package_share_directory("minos_description")

    # Monde chargé : world/<world>.sdf
    world_path = PathJoinSubstitution(
        [
            pkg_share,
            "world",
            [LaunchConfiguration("world"), TextSubstitution(text=".sdf")],
        ]
    )

    # Dossier share/ qui contient minos_description (voir GZ_SIM_RESOURCE_PATH).
    share_parent = os.path.dirname(pkg_share)

    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    gz_spawn_model_launch_source = os.path.join(
        ros_gz_sim_share, "launch", "gz_spawn_model.launch.py"
    )

    default_model_path = os.path.join(
        pkg_share, "description", "minos_urdf", "robot.urdf.xacro"
    )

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

    # Gazebo résout les URI package://minos_description/... (maillages du
    # robot et des mondes) en cherchant un dossier minos_description dans
    # GZ_SIM_RESOURCE_PATH. On y ajoute donc le dossier share/ parent.
    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join(
            [
                os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
                share_parent,
            ]
        ),
    )

    # Serveur Gazebo et pont ROS <-> Gazebo dans le même conteneur
    # (composition) : moins de surcoût pour transférer les messages des capteurs.
    gz_server = GzServer(
        world_sdf_file=world_path,
        container_name="ros_gz_container",
        create_own_container="True",
        use_composition="True",
    )

    # Topics pontés : voir config/bridge_config.yaml.
    ros_gz_bridge = RosGzBridge(
        bridge_name="ros_gz_bridge",
        config_file=bridge_config_path,
        container_name="ros_gz_container",
        create_own_container="False",
        use_composition="True",
    )

    # Fait apparaître le robot dans le monde à partir de /robot_description.
    # "world" doit correspondre au <world name="..."> du fichier .sdf.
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

    return LaunchDescription(
        [
            # Doit être avant gz_server pour que Gazebo trouve les maillages.
            set_gz_resource_path,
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
            # world : nom du monde, sans l'extension .sdf
            # (office, my_world, box_large, box_medium).
            DeclareLaunchArgument(
                name="world",
                default_value="office",
                description="Name of the world (without .sdf)",
            ),
            # Interface graphique de Gazebo (toujours lancée).
            ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen"),
            robot_state_publisher_node,
            gz_server,
            ros_gz_bridge,
            spawn_entity,
        ]
    )
