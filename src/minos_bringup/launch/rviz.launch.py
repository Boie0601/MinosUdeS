import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Package that holds this launch file and the rviz/ config folder
PKG = 'minos_bringup'


def generate_launch_description():
    default_cfg = os.path.join(
        get_package_share_directory(PKG), 'rviz', 'minos.rviz'
    )

    rviz_cfg = LaunchConfiguration('rviz_cfg')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_cfg',
            default_value=default_cfg,
            description='Path to the .rviz config file'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false'
        ),

        # Sync / QoS (same defaults as rtabmap_cam.launch.py)
        DeclareLaunchArgument('approx_sync', default_value='true', description='If timestamps of the input topics should be synchronized using approximate or exact time policy.'),
        DeclareLaunchArgument('approx_sync_max_interval', default_value='0.001', description='(sec) 0 means infinite interval duration (used with approx_sync=true)'),
        DeclareLaunchArgument('qos', default_value='2', description='General QoS used for sensor input data: 0=system default, 1=Reliable, 2=Best Effort.'),
        DeclareLaunchArgument('qos_image', default_value=LaunchConfiguration('qos'), description='Specific QoS used for image input data: 0=system default, 1=Reliable, 2=Best Effort.'),
        DeclareLaunchArgument('qos_camera_info', default_value=LaunchConfiguration('qos'), description='Specific QoS used for camera info input data: 0=system default, 1=Reliable, 2=Best Effort.'),

        # RGB-D related topics
        DeclareLaunchArgument('rgb_topic', default_value='/camera/camera/color/image_raw', description=''),
        DeclareLaunchArgument('depth_topic', default_value='/camera/camera/aligned_depth_to_color/image_raw', description=''),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera/color/camera_info', description=''),
        DeclareLaunchArgument('rgbd_topic', default_value='rgbd_image_relay', description=''),

        # Stereo related topics
        DeclareLaunchArgument('stereo_namespace', default_value='/stereo_camera', description=''),
        DeclareLaunchArgument('left_image_topic', default_value=[LaunchConfiguration('stereo_namespace'), '/left/image_rect_color'], description=''),
        DeclareLaunchArgument('right_image_topic', default_value=[LaunchConfiguration('stereo_namespace'), '/right/image_rect'], description='Use grayscale image for efficiency'),
        DeclareLaunchArgument('left_camera_info_topic', default_value=[LaunchConfiguration('stereo_namespace'), '/left/camera_info'], description=''),
        DeclareLaunchArgument('right_camera_info_topic', default_value=[LaunchConfiguration('stereo_namespace'), '/right/camera_info'], description=''),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rtabmap_util', executable='point_cloud_xyzrgb', name="point_cloud_xyzrgb", output='screen',
            emulate_tty=True,
            parameters=[{
                "use_sim_time": use_sim_time,
                "decimation": 4,
                "voxel_size": 0.0,
                "approx_sync": LaunchConfiguration('approx_sync'),
                "approx_sync_max_interval": LaunchConfiguration('approx_sync_max_interval'),
                "qos": LaunchConfiguration('qos_image'),
                "qos_camera_info": LaunchConfiguration('qos_camera_info')
            }],
            remappings=[
                ('left/image', LaunchConfiguration('left_image_topic')),
                ('right/image', LaunchConfiguration('right_image_topic')),
                ('left/camera_info', LaunchConfiguration('left_camera_info_topic')),
                ('right/camera_info', LaunchConfiguration('right_camera_info_topic')),
                ('rgb/image', LaunchConfiguration('rgb_topic')),
                ('depth/image', LaunchConfiguration('depth_topic')),
                ('rgb/camera_info', LaunchConfiguration('camera_info_topic')),
                ('rgbd_image', LaunchConfiguration('rgbd_topic')),
                ('cloud', 'voxel_cloud')]),
    ])
