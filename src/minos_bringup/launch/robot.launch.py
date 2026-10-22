import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ------------------------------------------------------------------
# Shared with the simulation launch file
# ------------------------------------------------------------------

# Same robot model as display.launch.py (simulation).
# >>> Set this to the exact file display.launch.py loads. <<<
URDF_FILE = os.path.join(
    get_package_share_directory('minos_description'),
    'urdf',
    'minos.urdf.xacro'
)

# Same RViz config as the simulation. Passed explicitly so
# rviz.launch.py doesn't fall back to its own default.
RVIZ_CONFIG = os.path.join(
    get_package_share_directory('minos_bringup'),
    'rviz',
    'minos.rviz'
)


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
    joint_states = LaunchConfiguration('joint_state_publisher')

    # Same xacro -> URDF as in simulation
    robot_description = ParameterValue(
        Command(['xacro ', URDF_FILE]),
        value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('navigation', default_value='false', description='Start Nav2 only after sensor/TF validation'),
        DeclareLaunchArgument('teleop', default_value='false'),
        DeclareLaunchArgument('rtabmap', default_value='false'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'hardware',
            default_value='true',
            description='Start PLC communication and wheel odometry'
        ),
        DeclareLaunchArgument(
            'joint_state_publisher',
            default_value='true',
            description='Publish /joint_states for non-fixed joints (wheels). '
                        'Set false if minos_hardware already publishes /joint_states.'
        ),

        # ----------------------------------------------------------
        # Robot model (same URDF as simulation, without Gazebo)
        # ----------------------------------------------------------
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': False}],
            condition=IfCondition(joint_states),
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

                'rgb_topic': '/camera/camera/color/image_raw',
                'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/camera/color/camera_info',

                'subscribe_scan': 'true',
                'scan_topic': '/scan',

                'visual_odometry': 'false',
                'icp_odometry': 'false',
                'odom_topic': '/odometry/filtered',

                'imu_topic': '/imu/data',

                'map_frame_id': 'map',
                'publish_tf_map': 'true',

                'rtabmap_viz': 'true',

                # Same as simulation: don't let RTAB-Map start its own RViz
                'rviz': 'false',
            },
            IfCondition(rtabmap)
        ),

        inc(
            'minos_navigation',
            'navigation.launch.py',
            {'use_sim_time': 'false'},
            IfCondition(navigation)
        ),

        # RViz (same config as simulation) + voxel_cloud for the camera point cloud
        inc(
            'minos_bringup',
            'rviz.launch.py',
            {
                'use_sim_time': 'false',
                'rviz_cfg': RVIZ_CONFIG,

                'rgb_topic': '/camera/camera/color/image_raw',
                'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/camera/color/camera_info',
            },
            IfCondition(rviz)
        ),
    ])
