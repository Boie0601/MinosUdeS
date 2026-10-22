# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Adapted for Minos: shared RViz launch for simulation and the real robot.
#   - 'rviz_cfg' selects the RViz config (default: minos_bringup/rviz/minos.rviz)
#   - 'rgb_topic' / 'depth_topic' / 'camera_info_topic' feed voxel_cloud,
#     which builds the camera point cloud shown in RViz.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString


def generate_launch_description():
    bringup_dir = get_package_share_directory('minos_bringup')

    # Launch configuration variables
    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    rviz_config_file = LaunchConfiguration('rviz_cfg')
    use_sim_time = LaunchConfiguration('use_sim_time')

    voxel_cloud = LaunchConfiguration('voxel_cloud')
    rgb_topic = LaunchConfiguration('rgb_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')

    # ------------------------------------------------------------------
    # Arguments
    # ------------------------------------------------------------------
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='navigation',
        description=(
            'Top-level namespace. The value will be used to replace the '
            '<robot_namespace> keyword on the rviz config file.'
        ),
    )

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Whether to apply a namespace to the navigation stack',
    )

    # Same name as the argument passed by the sim and real-robot launch files
    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        'rviz_cfg',
        default_value=os.path.join(bringup_dir, 'rviz', 'minos.rviz'),
        description='Full path to the RViz config file to use',
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true',
    )

    declare_voxel_cloud_cmd = DeclareLaunchArgument(
        'voxel_cloud',
        default_value='true',
        description='Build the camera point cloud (topic: /voxel_cloud)',
    )

    # Defaults = real robot (RealSense D415). The simulation overrides them.
    declare_rgb_topic_cmd = DeclareLaunchArgument(
        'rgb_topic',
        default_value='/camera/camera/color/image_raw',
    )

    declare_depth_topic_cmd = DeclareLaunchArgument(
        'depth_topic',
        default_value='/camera/camera/aligned_depth_to_color/image_raw',
    )

    declare_camera_info_topic_cmd = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera/color/camera_info',
    )

    # ------------------------------------------------------------------
    # RViz
    # ------------------------------------------------------------------
    start_rviz_cmd = Node(
        condition=UnlessCondition(use_namespace),
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    namespaced_rviz_config_file = ReplaceString(
        source_file=rviz_config_file,
        replacements={'<robot_namespace>': ('/', namespace)},
    )

    start_namespaced_rviz_cmd = Node(
        condition=IfCondition(use_namespace),
        package='rviz2',
        executable='rviz2',
        namespace=namespace,
        arguments=['-d', namespaced_rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        remappings=[
            ('/map', 'map'),
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/goal_pose', 'goal_pose'),
            ('/clicked_point', 'clicked_point'),
            ('/initialpose', 'initialpose'),
        ],
    )

    # ------------------------------------------------------------------
    # voxel_cloud: RGB + depth -> point cloud for RViz
    # ------------------------------------------------------------------
    start_voxel_cloud_cmd = Node(
        condition=IfCondition(voxel_cloud),
        package='rtabmap_util',
        executable='point_cloud_xyzrgb',
        name='voxel_cloud',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'decimation': 4,
            'voxel_size': 0.0,
            'approx_sync': True,
        }],
        remappings=[
            ('rgb/image', rgb_topic),
            ('depth/image', depth_topic),
            ('rgb/camera_info', camera_info_topic),
            ('cloud', 'voxel_cloud'),
        ],
    )

    # Closing RViz shuts down this launch
    exit_event_handler = RegisterEventHandler(
        condition=UnlessCondition(use_namespace),
        event_handler=OnProcessExit(
            target_action=start_rviz_cmd,
            on_exit=EmitEvent(event=Shutdown(reason='rviz exited')),
        ),
    )

    exit_event_handler_namespaced = RegisterEventHandler(
        condition=IfCondition(use_namespace),
        event_handler=OnProcessExit(
            target_action=start_namespaced_rviz_cmd,
            on_exit=EmitEvent(event=Shutdown(reason='rviz exited')),
        ),
    )

    # ------------------------------------------------------------------
    # Launch description
    # ------------------------------------------------------------------
    ld = LaunchDescription()

    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_namespace_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_voxel_cloud_cmd)
    ld.add_action(declare_rgb_topic_cmd)
    ld.add_action(declare_depth_topic_cmd)
    ld.add_action(declare_camera_info_topic_cmd)

    ld.add_action(start_rviz_cmd)
    ld.add_action(start_namespaced_rviz_cmd)
    ld.add_action(start_voxel_cloud_cmd)

    ld.add_action(exit_event_handler)
    ld.add_action(exit_event_handler_namespaced)

    return ld
