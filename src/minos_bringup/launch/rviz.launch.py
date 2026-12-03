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
# Adapté pour Minos : launch RViz commun à la simulation et au vrai robot.
#   - 'rviz_cfg' choisit la config RViz (défaut : minos_bringup/rviz/minos.rviz)
#   - 'rgb_topic' / 'depth_topic' / 'camera_info_topic' alimentent voxel_cloud,
#     qui construit le nuage de points de la caméra affiché dans RViz.
#
# Lancé par robot.launch.py avec rviz:=true (ou directement à la main).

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

    # Variables de configuration du launch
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

    # namespace : namespace dans lequel RViz est lancé (seulement si
    # use_namespace:=true). Sa valeur remplace aussi le mot-clé
    # <robot_namespace> dans le fichier de config RViz.
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='navigation',
        description=(
            'Top-level namespace. The value will be used to replace the '
            '<robot_namespace> keyword on the rviz config file.'
        ),
    )

    # use_namespace : choisit quelle version de RViz est lancée.
    #   false = RViz normal, topics globaux (/map, /tf, ...) (défaut)
    #   true  = RViz dans le namespace ci-dessus, avec les topics remappés
    #           dans ce namespace. Utile seulement si la pile de navigation
    #           tourne elle aussi dans un namespace.
    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Whether to apply a namespace to the navigation stack',
    )

    # rviz_cfg : chemin complet du fichier .rviz à charger (panneaux,
    # affichages, topics). Même nom que l'argument passé par les launch de
    # la simulation et du vrai robot.
    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        'rviz_cfg',
        default_value=os.path.join(bringup_dir, 'rviz', 'minos.rviz'),
        description='Full path to the RViz config file to use',
    )

    # use_sim_time : true = utilise l'horloge de la simulation (Gazebo,
    # topic /clock). false sur le vrai robot, sinon RViz attend une horloge
    # qui n'arrive jamais et n'affiche rien.
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true',
    )

    # voxel_cloud : lance le nœud voxel_cloud qui fabrique le nuage de
    # points 3D de la caméra (topic /voxel_cloud) pour l'afficher dans RViz.
    # Mettre à false pour alléger si on n'a pas besoin de la vue 3D.
    declare_voxel_cloud_cmd = DeclareLaunchArgument(
        'voxel_cloud',
        default_value='true',
        description='Build the camera point cloud (topic: /voxel_cloud)',
    )

    # Topics de la caméra utilisés par voxel_cloud.
    # Valeurs par défaut = vrai robot (RealSense D415). La simulation les
    # remplace par ses propres topics.

    # rgb_topic : image couleur.
    declare_rgb_topic_cmd = DeclareLaunchArgument(
        'rgb_topic',
        default_value='/camera/camera/color/image_raw',
    )

    # depth_topic : image de profondeur, alignée sur l'image couleur
    # (chaque pixel de profondeur correspond au même pixel couleur).
    declare_depth_topic_cmd = DeclareLaunchArgument(
        'depth_topic',
        default_value='/camera/camera/aligned_depth_to_color/image_raw',
    )

    # camera_info_topic : paramètres intrinsèques de la caméra (focale,
    # centre optique), nécessaires pour projeter les pixels en 3D.
    declare_camera_info_topic_cmd = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera/color/camera_info',
    )

    # ------------------------------------------------------------------
    # RViz
    # ------------------------------------------------------------------

    # RViz sans namespace (cas normal, use_namespace:=false).
    start_rviz_cmd = Node(
        condition=UnlessCondition(use_namespace),
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Copie de la config RViz où <robot_namespace> est remplacé par
    # "/<namespace>", pour que les affichages pointent vers les bons topics.
    namespaced_rviz_config_file = ReplaceString(
        source_file=rviz_config_file,
        replacements={'<robot_namespace>': ('/', namespace)},
    )

    # RViz dans un namespace (use_namespace:=true).
    # Les remappings transforment les topics absolus (/map, /tf, ...) en
    # topics relatifs, pour qu'ils soient pris dans le namespace.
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
    # voxel_cloud : couleur + profondeur -> nuage de points pour RViz
    # ------------------------------------------------------------------
    # Nœud point_cloud_xyzrgb de RTAB-Map : combine l'image couleur, la
    # profondeur et camera_info pour publier un nuage de points coloré
    # sur /voxel_cloud.
    start_voxel_cloud_cmd = Node(
        condition=IfCondition(voxel_cloud),
        package='rtabmap_util',
        executable='point_cloud_xyzrgb',
        name='voxel_cloud',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            # decimation : réduit la résolution de l'image d'un facteur 4
            # avant de créer le nuage -> beaucoup moins de points, plus léger.
            'decimation': 4,
            # voxel_size : 0.0 = pas de filtrage par voxel supplémentaire.
            'voxel_size': 0.0,
            # approx_sync : synchronisation approximative des images couleur
            # et profondeur (leurs timestamps ne sont pas exactement égaux).
            'approx_sync': True,
        }],
        remappings=[
            ('rgb/image', rgb_topic),
            ('depth/image', depth_topic),
            ('rgb/camera_info', camera_info_topic),
            ('cloud', 'voxel_cloud'),
        ],
    )

    # ------------------------------------------------------------------
    # Fermeture
    # ------------------------------------------------------------------
    # Fermer la fenêtre RViz arrête tout ce launch (y compris voxel_cloud).
    # Attention : si ce fichier est inclus par robot.launch.py, ça arrête
    # aussi tout le reste du robot.
    exit_event_handler = RegisterEventHandler(
        condition=UnlessCondition(use_namespace),
        event_handler=OnProcessExit(
            target_action=start_rviz_cmd,
            on_exit=EmitEvent(event=Shutdown(reason='rviz exited')),
        ),
    )

    # Même chose pour la version avec namespace.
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

    # Arguments
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_namespace_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_voxel_cloud_cmd)
    ld.add_action(declare_rgb_topic_cmd)
    ld.add_action(declare_depth_topic_cmd)
    ld.add_action(declare_camera_info_topic_cmd)

    # Nœuds (un seul des deux RViz démarre, selon use_namespace)
    ld.add_action(start_rviz_cmd)
    ld.add_action(start_namespaced_rviz_cmd)
    ld.add_action(start_voxel_cloud_cmd)

    # Arrêt du launch à la fermeture de RViz
    ld.add_action(exit_event_handler)
    ld.add_action(exit_event_handler_namespaced)

    return ld
