import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Simulation maps live here, one database per Gazebo world.
# SQLite does not create missing directories, so make sure it exists.
MAPS_DIR = os.path.expanduser('~/Minos/src/minos_navigation/maps')
os.makedirs(MAPS_DIR, exist_ok=True)


def include_launch(package, filename, args=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(package),
                'launch',
                filename
            )
        ),
        launch_arguments=(args or {}).items(),
        condition=condition,
    )


def generate_launch_description():
    world = LaunchConfiguration('world')
    navigation = LaunchConfiguration('navigation')
    rtabmap = LaunchConfiguration('rtabmap')
    main_rviz = LaunchConfiguration('main_rviz')
    teleop = LaunchConfiguration('teleop')
    rtabmap_viz = LaunchConfiguration('rtabmap_viz')
    localization = LaunchConfiguration('localization')
    localization_tags_only = LaunchConfiguration('localization_tags_only')
    grid_from_depth = LaunchConfiguration('grid_from_depth')
    database_path = LaunchConfiguration('database_path')
    initial_pose = LaunchConfiguration('initial_pose')
    twist_mux = LaunchConfiguration('twist_mux')
    state_machine = LaunchConfiguration('state_machine')


    # Passed explicitly: rtabmap.launch.py also declares 'rviz_cfg' and its
    # default would otherwise leak into rviz.launch.py.
    rviz_config = os.path.join(
        get_package_share_directory('minos_bringup'),
        'rviz',
        'minos.rviz'
    )

    return LaunchDescription([
        DeclareLaunchArgument('twist_mux', default_value='true'),

        DeclareLaunchArgument(
            'state_machine',
            default_value='true',
            description='Simplified state machine (no PLC) for the RViz panel. '
                        'The robot only moves in Autonome/Manuel.'
        ),

        DeclareLaunchArgument(
            'world',
            default_value='office'
        ),

        DeclareLaunchArgument(
            'navigation',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'rtabmap',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'main_rviz',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'teleop',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'rtabmap_viz',
            default_value='false'
        ),

        # ----------------------------------------------------------
        # RTAB-Map mode and database
        #
        # Mapping:       localization:=false (default)
        # Load the map:  localization:=true
        # Tags only:     localization:=true localization_tags_only:=true
        # ----------------------------------------------------------
        DeclareLaunchArgument(
            'localization',
            default_value='false',
            description='true = load the saved map and localize in it; '
                        'false = mapping (adds to the database).'
        ),

        DeclareLaunchArgument(
            'localization_tags_only',
            default_value='false',
            description='With localization:=true: relocalize from AprilTags only '
                        '(no camera image matching, no lidar proximity). Ignored when mapping.'
        ),

        DeclareLaunchArgument(
            'grid_from_depth',
            default_value='false',
            description='Occupancy grid source: false = lidar only (like main), '
                        'true = lidar + camera depth (sees tables, shelves, overhangs).'
        ),

        DeclareLaunchArgument(
            'database_path',
            # e.g. ~/maps/minos_sim_office.db for world:=office
            default_value=[os.path.join(MAPS_DIR, 'minos_sim_'), world, '.db'],
            description='RTAB-Map database for this simulated world '
                        '(kept separate from the real-robot database).'
        ),

        DeclareLaunchArgument(
            'initial_pose',
            default_value='',
            description='Localization mode only: "x y z roll pitch yaw" of the '
                        'robot in the map frame at startup. Empty = RTAB-Map default.'
        ),

        # ----------------------------------------------------------
        # Gazebo + robot_state_publisher + Gazebo/ROS bridge
        # ----------------------------------------------------------
        include_launch(
            'minos_description',
            'display.launch.py',
            {
                'use_sim_time': 'true',
                'world': world,
            },
        ),

        # ----------------------------------------------------------
        # EKF
        #
        # /odom + /imu/data -> /odometry/filtered
        # Publishes odom -> base_footprint
        # ----------------------------------------------------------
        include_launch(
            'minos_localization',
            'localization.launch.py',
            {
                'use_sim_time': 'true',
            },
        ),

        # ----------------------------------------------------------
        # Teleoperation + twist_mux
        # ----------------------------------------------------------
        include_launch(
            'minos_bringup',
            'twist_mux.launch.py',
            {'use_sim_time': 'true'},
            IfCondition(twist_mux)
        ),
        include_launch(
            'minos_teleop',
            'teleop.launch.py',
            {
                'use_sim_time': 'true',
            },
            condition=IfCondition(teleop),
        ),

        # ----------------------------------------------------------
        # Simulated state machine (no PLC)
        #
        # RViz panel -> /robot_state, drives the twist_mux locks
        # ----------------------------------------------------------
        Node(
            package='minos_hardware',
            executable='sim_state_machine',
            name='state_machine',
            output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(state_machine),
        ),

        # ----------------------------------------------------------
        # RTAB-Map
        #
        # Uses EKF odometry.
        # Publishes map -> odom.
        # ----------------------------------------------------------
        include_launch(
            'minos_rtabmap',
            'rtabmap_cam.launch.py',
            {
                'use_sim_time': 'true',
                'frame_id': 'base_footprint',

                # Mapping vs. localization, and which map file to use
                'localization': localization,
                'localization_tags_only': localization_tags_only,
                'grid_from_depth': grid_from_depth,
                'database_path': database_path,
                'initial_pose': initial_pose,

                'visual_odometry': 'false',
                'odom_topic': '/odometry/filtered',

                'imu_topic': '/imu/data',

                'rgb_topic': '/depth_camera/image_raw',
                'depth_topic': '/depth_camera/depth_image',
                'camera_info_topic': '/depth_camera/camera_info',

                'scan_topic': '/scan',
                'subscribe_scan': 'true',

                'map_frame_id': 'map',
                'publish_tf_map': 'true',

                # RTAB-Map GUI is optional.
                'rtabmap_viz': rtabmap_viz,

                # Do not let RTAB-Map launch another RViz.
                'rviz': 'false',
            },
            condition=IfCondition(rtabmap),
        ),

        # ----------------------------------------------------------
        # Nav2
        # ----------------------------------------------------------
        include_launch(
            'minos_navigation',
            'navigation.launch.py',
            {
                'use_sim_time': 'true',
                'depth_topic': '/depth_camera/depth_image',
                'depth_camera_info_topic': '/depth_camera/camera_info',
            },
            condition=IfCondition(navigation),
        ),

        # ----------------------------------------------------------
        # RViz
        # ----------------------------------------------------------
        include_launch(
            'minos_bringup',
            'rviz.launch.py',
            {
                'use_sim_time': 'true',
                'rviz_cfg': rviz_config,

                'rgb_topic': '/depth_camera/image_raw',
                'depth_topic': '/depth_camera/depth_image',
                'camera_info_topic': '/depth_camera/camera_info',
            },
            condition=IfCondition(main_rviz),
        ),
    ])
