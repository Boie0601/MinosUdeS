import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Maps live here (shared with the simulation maps, different file name).
# SQLite does not create missing directories, so make sure it exists.
MAPS_DIR = os.path.expanduser('~/Minos/src/minos_navigation/maps')
os.makedirs(MAPS_DIR, exist_ok=True)


def inc(pkg, file, args=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), 'launch', file)
        ),
        launch_arguments=(args or {}).items(),
        condition=condition
    )


def generate_launch_description():
    navigation = LaunchConfiguration('navigation')
    teleop = LaunchConfiguration('teleop')
    rtabmap = LaunchConfiguration('rtabmap')
    lidar = LaunchConfiguration('lidar')
    camera = LaunchConfiguration('camera')
    imu = LaunchConfiguration('imu')
    hardware = LaunchConfiguration('hardware')
    rviz = LaunchConfiguration('rviz')
    twist_mux = LaunchConfiguration('twist_mux')
    rtabmap_viz = LaunchConfiguration('rtabmap_viz')
    rtabmap_log_level = LaunchConfiguration('rtabmap_log_level')
    localization = LaunchConfiguration('localization')
    localization_tags_only = LaunchConfiguration('localization_tags_only')
    grid_from_depth = LaunchConfiguration('grid_from_depth')
    database_path = LaunchConfiguration('database_path')
    initial_pose = LaunchConfiguration('initial_pose')

    return LaunchDescription([
        DeclareLaunchArgument('navigation', default_value='false', description='Start Nav2 only after sensor/TF validation'),
        DeclareLaunchArgument('teleop', default_value='false'),
        DeclareLaunchArgument('rtabmap', default_value='true'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('rtabmap_viz', default_value='false', description='Launch the RTAB-Map GUI (rtabmap_viz).'),
        DeclareLaunchArgument(
            'rtabmap_log_level',
            default_value='warn',
            description='rtabmap node log level. warn = quiet; info = one stats line per '
                        'update plus localization/loop-closure messages; debug = very verbose.'
        ),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('twist_mux', default_value='true'),
        DeclareLaunchArgument(
            'hardware',
            default_value='true',
            description='Start PLC communication and wheel odometry'
        ),

        # RTAB-Map mode and database
        #
        # Mapping:       localization:=false (default)
        # Load the map:  localization:=true
        # Tags only:     localization:=true localization_tags_only:=true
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

        # Robot model / fixed TFs
        inc(
            'minos_description',
            'description.launch.py',
            {'use_sim_time': 'false'}
        ),

        # RPLIDAR A2M12 -> /scan
        inc(
            'sllidar_ros2',
            'sllidar_a2m12_launch.py',
            condition=IfCondition(lidar)
        ),

        # Intel RealSense D415
        inc(
            'realsense_d415',
            'rs_launch.py',
            {
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_sync': 'true',
                'align_depth.enable': 'true',
                'publish_tf': 'true',
            },
            IfCondition(camera)
        ),

        # TM151 AHRS
        inc(
            'tm_imu',
            'imu.launch.py',
            condition=IfCondition(imu)
        ),

        # PLC / motors:
        # /cmd_vel -> PLC
        # PLC -> /motor_left_state + /motor_right_state
        # motor_to_odom -> /odom
        inc(
            'minos_hardware',
            'hardware.launch.py',
            condition=IfCondition(hardware)
        ),

        # EKF:
        # /odom + /imu/data -> /odometry/filtered
        # EKF owns odom -> base_footprint
        inc(
            'minos_localization',
            'localization.launch.py',
            {'use_sim_time': 'false'}
        ),

        # Joystick -> twist_mux -> /cmd_vel
        inc(
            'minos_teleop',
            'teleop.launch.py',
            {'use_sim_time': 'false'},
            IfCondition(teleop)
        ),

        # RTAB-Map owns map -> odom
        inc(
            'minos_rtabmap',
            'rtabmap_cam.launch.py',
            {
                'use_sim_time': 'false',
                'frame_id': 'base_footprint',

                # Mapping vs. localization, and which map file to use
                'localization': localization,
                'localization_tags_only': localization_tags_only,
                'grid_from_depth': grid_from_depth,
                'database_path': database_path,
                'initial_pose': initial_pose,

                'rgb_topic': '/camera/camera/color/image_raw',
                'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/camera/color/camera_info',

                'subscribe_scan': 'true',
                'scan_topic': '/scan',

                'visual_odometry': 'false',
                'odom_topic': '/odometry/filtered',

                'imu_topic': '/imu/data',

                'map_frame_id': 'map',
                'publish_tf_map': 'true',

                'rviz': 'false',
                'rtabmap_viz': rtabmap_viz,

                'log_level': rtabmap_log_level,   # warn hides the rtabmap INFO stats line OR info
            },
            IfCondition(rtabmap)
        ),

        inc(
            'minos_navigation',
            'navigation.launch.py',
            {'use_sim_time': 'false'},
            IfCondition(navigation)
        ),

        # RViz + voxel_cloud for the camera point cloud
        inc(
            'minos_bringup',
            'rviz.launch.py',
            {
                'use_sim_time': 'false',

                'rgb_topic': '/camera/camera/color/image_raw',
                'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/camera/color/camera_info',
            },
            IfCondition(rviz)
        ),

        # twist_mux: /cmd_vel_teleop + /cmd_vel_nav_safe -> /cmd_vel
        inc(
            'minos_bringup',
            'twist_mux.launch.py',
            {'use_sim_time': 'false'},
            IfCondition(twist_mux)
        ),
    ])
