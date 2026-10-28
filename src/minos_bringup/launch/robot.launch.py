import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Same maps folder as the simulation, but a separate database for the
# real robot (the simulation uses minos_sim_<world>.db).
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
    navigation = LaunchConfiguration('navigation')
    rtabmap = LaunchConfiguration('rtabmap')
    main_rviz = LaunchConfiguration('main_rviz')
    teleop = LaunchConfiguration('teleop')
    rtabmap_viz = LaunchConfiguration('rtabmap_viz')
    localization = LaunchConfiguration('localization')
    database_path = LaunchConfiguration('database_path')
    initial_pose = LaunchConfiguration('initial_pose')
    lidar = LaunchConfiguration('lidar')
    camera = LaunchConfiguration('camera')
    imu = LaunchConfiguration('imu')
    hardware = LaunchConfiguration('hardware')

    # Passed explicitly: rtabmap.launch.py also declares 'rviz_cfg' and its
    # default would otherwise leak into rviz.launch.py.
    rviz_config = os.path.join(
        get_package_share_directory('minos_bringup'),
        'rviz',
        'minos.rviz'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'navigation',
            default_value='false',
            description='Start Nav2 only after sensor/TF validation.'
        ),

        DeclareLaunchArgument(
            'rtabmap',
            default_value='false'
        ),

        # RViz normally runs on the laptop, not on the robot.
        DeclareLaunchArgument(
            'main_rviz',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'teleop',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'rtabmap_viz',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'lidar',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'camera',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'imu',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'hardware',
            default_value='true',
            description='Start PLC communication and wheel odometry.'
        ),

        # ----------------------------------------------------------
        # RTAB-Map mode and database
        #
        # Mapping:       localization:=false
        # Load the map:  localization:=true (default)
        # ----------------------------------------------------------
        DeclareLaunchArgument(
            'localization',
            default_value='true',
            description='true = load the saved map and localize in it; '
                        'false = mapping (adds to the database).'
        ),

        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.join(MAPS_DIR, 'minos_real.db'),
            description='RTAB-Map database for the real robot '
                        '(kept separate from the simulation databases).'
        ),

        DeclareLaunchArgument(
            'initial_pose',
            default_value='',
            description='Localization mode only: "x y z roll pitch yaw" of the '
                        'robot in the map frame at startup. Empty = RTAB-Map default.'
        ),

        # ----------------------------------------------------------
        # robot_state_publisher (same URDF as simulation, no Gazebo)
        # ----------------------------------------------------------
        include_launch(
            'minos_description',
            'description.launch.py',
            {
                'use_sim_time': 'false',
            },
        ),

        # Wheel joints: motor_to_odom publishes /joint_states when the
        # hardware is running. Without it, publish zeros so the wheel
        # TFs still exist (bench testing the sensors).
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': False}],
            condition=UnlessCondition(hardware),
        ),

        # ----------------------------------------------------------
        # Sensors
        # ----------------------------------------------------------

        # RPLIDAR A2M12 -> /scan
        include_launch(
            'sllidar_ros2',
            'sllidar_a2m12_launch.py',
            condition=IfCondition(lidar),
        ),

        # Intel RealSense D415 -> /camera/camera/...
        include_launch(
            'realsense_d415',
            'rs_launch.py',
            {
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_sync': 'true',
                'align_depth.enable': 'true',
                'publish_tf': 'true',
            },
            condition=IfCondition(camera),
        ),

        # TM151 AHRS -> /imu/data
        include_launch(
            'tm_imu',
            'imu.launch.py',
            condition=IfCondition(imu),
        ),

        # ----------------------------------------------------------
        # PLC / motors
        #
        # /cmd_vel -> PLC
        # PLC -> /motor_left_state + /motor_right_state
        # motor_to_odom -> /odom + /joint_states
        # ----------------------------------------------------------
        include_launch(
            'minos_hardware',
            'hardware.launch.py',
            condition=IfCondition(hardware),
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
                'use_sim_time': 'false',
            },
        ),

        # ----------------------------------------------------------
        # Teleoperation + twist_mux
        # ----------------------------------------------------------
        include_launch(
            'minos_teleop',
            'teleop.launch.py',
            {
                'use_sim_time': 'false',
            },
            condition=IfCondition(teleop),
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
                'use_sim_time': 'false',
                'frame_id': 'base_footprint',

                # Mapping vs. localization, and which map file to use
                'localization': localization,
                'database_path': database_path,
                'initial_pose': initial_pose,

                'visual_odometry': 'false',
                'icp_odometry': 'false',
                'odom_topic': '/odometry/filtered',

                'imu_topic': '/imu/data',

                'rgb_topic': '/camera/camera/color/image_raw',
                'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/camera/color/camera_info',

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
                'use_sim_time': 'false',
            },
            condition=IfCondition(navigation),
        ),

        # ----------------------------------------------------------
        # RViz (off by default on the robot: main_rviz:=true to start it)
        # ----------------------------------------------------------
        include_launch(
            'minos_bringup',
            'rviz.launch.py',
            {
                'use_sim_time': 'false',
                'rviz_cfg': rviz_config,

                'rgb_topic': '/camera/camera/color/image_raw',
                'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/camera/color/camera_info',
            },
            condition=IfCondition(main_rviz),
        ),
    ])
