import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def inc(pkg, file, args=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(pkg),
                'launch',
                file
            )
        ),
        launch_arguments=(args or {}).items(),
        condition=condition
    )


def generate_launch_description():

    # ============================================================
    # Launch configurations
    # ============================================================

    navigation = LaunchConfiguration('navigation')
    teleop = LaunchConfiguration('teleop')
    rtabmap = LaunchConfiguration('rtabmap')

    lidar = LaunchConfiguration('lidar')
    camera = LaunchConfiguration('camera')
    imu = LaunchConfiguration('imu')


    return LaunchDescription([

        # ========================================================
        # Launch arguments
        # ========================================================

        DeclareLaunchArgument(
            'navigation',
            default_value='false',
            description='Start Nav2 only after sensor/TF validation'
        ),

        DeclareLaunchArgument(
            'teleop',
            default_value='true',
            description='Start joystick teleoperation'
        ),

        DeclareLaunchArgument(
            'rtabmap',
            default_value='false',
            description='Start RTAB-Map'
        ),

        DeclareLaunchArgument(
            'lidar',
            default_value='true',
            description='Start RPLIDAR A2M12'
        ),

        DeclareLaunchArgument(
            'camera',
            default_value='true',
            description='Start Intel RealSense D415'
        ),

        DeclareLaunchArgument(
            'imu',
            default_value='true',
            description='Start TM151 AHRS'
        ),


        # ========================================================
        # Robot description / static TF
        # ========================================================

        inc(
            'minos_description',
            'description.launch.py',
            {
                'use_sim_time': 'false'
            }
        ),


        # ========================================================
        # RPLIDAR A2M12
        #
        # Expected output:
        #   /scan
        # ========================================================

        inc(
            'sllidar_ros2',
            'sllidar_a2m12_launch.py',
            condition=IfCondition(lidar)
        ),


        # ========================================================
        # Intel RealSense D415
        #
        # RGB + Depth
        # Depth aligned to RGB
        # ========================================================

        inc(
            'realsense2_camera',
            'rs_launch.py',
            {
                'enable_color': 'true',
                'enable_depth': 'true',

                # Synchronize RGB/depth
                'enable_sync': 'true',

                # Align depth to RGB optical frame
                'align_depth.enable': 'true',

                # Publish camera TF tree
                'publish_tf': 'true',
            },
            IfCondition(camera)
        ),


        # ========================================================
        # TM151 AHRS
        #
        # Expected output:
        #   /imu/data
        # ========================================================

        inc(
            'tm_imu',
            'tm_imu.launch.py',
            condition=IfCondition(imu)
        ),


        # ========================================================
        # Localization / EKF
        #
        # Expected:
        #
        #   PLC/wheel odom -> /odom
        #   TM151          -> /imu/data
        #
        #                 EKF
        #                  |
        #                  v
        #         /odometry/filtered
        #
        # EKF owns:
        #   odom -> base_footprint
        # ========================================================

        inc(
            'minos_localization',
            'localization.launch.py',
            {
                'use_sim_time': 'false'
            }
        ),


        # ========================================================
        # Teleoperation
        #
        # Controller
        #     |
        #    /joy
        #     |
        # teleop_twist_joy
        #     |
        # twist_stamper
        #     |
        # twist_mux
        #     |
        # /cmd_vel
        #     |
        # PLC interface
        # ========================================================

        inc(
            'minos_teleop',
            'teleop.launch.py',
            {
                'use_sim_time': 'false'
            },
            IfCondition(teleop)
        ),


        # ========================================================
        # RTAB-Map
        #
        # D415:
        #   RGB
        #   aligned depth
        #   camera info
        #
        # A2M12:
        #   /scan
        #
        # EKF:
        #   /odometry/filtered
        #
        # TM151:
        #   /imu/data
        #
        # RTAB-Map owns:
        #   map -> odom
        # ========================================================

        inc(
            'minos_rtabmap',
            'rtabmap.launch.py',
            {
                'use_sim_time': 'false',

                # ----------------------------
                # Robot frame
                # ----------------------------

                'frame_id': 'base_footprint',

                # ----------------------------
                # RealSense D415
                # ----------------------------

                'rgb_topic':
                    '/camera/camera/color/image_raw',

                'depth_topic':
                    '/camera/camera/aligned_depth_to_color/image_raw',

                'camera_info_topic':
                    '/camera/camera/color/camera_info',

                # ----------------------------
                # RPLIDAR A2M12
                # ----------------------------

                'subscribe_scan': 'true',
                'scan_topic': '/scan',

                # ----------------------------
                # Odometry
                #
                # IMPORTANT:
                # EKF is our odometry source.
                # Do NOT start RTAB-Map visual
                # odometry in parallel.
                # ----------------------------

                'visual_odometry': 'false',
                'icp_odometry': 'false',

                'odom_topic':
                    '/odometry/filtered',

                # ----------------------------
                # TM151
                # ----------------------------

                'imu_topic':
                    '/imu/data',

                # ----------------------------
                # TF
                # ----------------------------

                'map_frame_id': 'map',

                # RTAB-Map owns map -> odom
                'publish_tf_map': 'true',

                # ----------------------------
                # GUI
                #
                # Don't spawn additional
                # RTAB-Map/RViz windows.
                # ----------------------------

                'rviz': 'false',
                'rtabmap_viz': 'false',
            },
            IfCondition(rtabmap)
        ),


        # ========================================================
        # Nav2
        #
        # Nav2 uses:
        #   map
        #   /scan
        #   /odometry/filtered
        #
        # Nav2 velocity output should ultimately go:
        #
        # /cmd_vel_nav
        #       |
        #   twist_mux
        #       |
        #   /cmd_vel
        #       |
        #      PLC
        # ========================================================

        inc(
            'minos_navigation',
            'navigation.launch.py',
            {
                'use_sim_time': 'false'
            },
            IfCondition(navigation)
        ),
    ])