import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Les maps de la simulation sont définies ici, une base de données par monde
# Gazebo. Créé automatiquement si absent (RTAB-Map / SQLite ne crée pas les
# dossiers parents).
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


    # Config RViz passée explicitement : rtabmap.launch.py déclare aussi
    # 'rviz_cfg', et sa valeur par défaut se retrouverait sinon dans
    # rviz.launch.py.
    rviz_config = os.path.join(
        get_package_share_directory('minos_bringup'),
        'rviz',
        'minos.rviz'
    )

    return LaunchDescription([
        # ------------------------------------------------------------------
        # Activation des sous-systèmes (true/false)
        # ------------------------------------------------------------------

        # twist_mux : lance le multiplexeur de commandes de vitesse
        # (config : minos_bringup/config/twist_mux.yaml).
        # Choisit, selon la priorité, une seule source parmi
        # /cmd_vel_joy, /cmd_vel_teleop, /cmd_vel_student et /cmd_vel_nav_safe,
        # et la republie sur /cmd_vel. Les verrous (/emergency_stop,
        # /block_stop, /block_autonome) peuvent bloquer les commandes.
        # Sans lui, aucune commande n'arrive au robot simulé dans Gazebo.
        DeclareLaunchArgument('twist_mux', default_value='true'),

        # state_machine : lance une machine d'états simplifiée (sans PLC),
        # pilotée depuis le panneau RViz. Elle publie /robot_state et gère
        # les verrous du twist_mux : le robot ne bouge qu'en mode
        # Autonome ou Manuel.
        DeclareLaunchArgument(
            'state_machine',
            default_value='true',
            description='Simplified state machine (no PLC) for the RViz panel. '
                        'The robot only moves in Autonome/Manuel.'
        ),

        # world : nom du monde Gazebo à charger (sans l'extension .sdf),
        # pris dans minos_description/world/ (ex. office, my_world,
        # box_large, box_medium). Détermine aussi le nom de la base
        # RTAB-Map par défaut (voir database_path).
        DeclareLaunchArgument(
            'world',
            default_value='office'
        ),

        # navigation : lance Nav2 (planification + suivi de trajectoire).
        # Activé par défaut en simulation : pas de risque matériel.
        DeclareLaunchArgument(
            'navigation',
            default_value='true'
        ),

        # rtabmap : lance RTAB-Map (SLAM). C'est lui qui publie la TF map -> odom
        # et la carte d'occupation. Sans lui, pas de frame "map".
        DeclareLaunchArgument(
            'rtabmap',
            default_value='true'
        ),

        # main_rviz : ouvre RViz avec la config minos.rviz (+ le nœud
        # voxel_cloud pour afficher le nuage de points de la caméra simulée).
        DeclareLaunchArgument(
            'main_rviz',
            default_value='true'
        ),

        # teleop : lance minos_teleop/teleop.launch.py, c.-à-d. la manette
        # (joystick -> /cmd_vel_joy), un twist_mux propre au package teleop,
        # et publie /manuel_active = true.
        DeclareLaunchArgument(
            'teleop',
            default_value='false'
        ),

        # rtabmap_viz : ouvre l'interface graphique de RTAB-Map (debug du SLAM,
        # fermetures de boucle, etc.). Consomme des ressources, false par défaut.
        DeclareLaunchArgument(
            'rtabmap_viz',
            default_value='false'
        ),

        # ------------------------------------------------------------------
        # Mode RTAB-Map et base de données
        #
        # Cartographie :          localization:=false (défaut)
        # Charger la carte :      localization:=true
        # AprilTags seulement :   localization:=true localization_tags_only:=true
        # ------------------------------------------------------------------

        # localization : choisit le mode de RTAB-Map.
        #   false = cartographie : on construit / complète la carte dans la base.
        #   true  = localisation : on charge la carte sauvegardée et on s'y
        #           localise, sans la modifier.
        # Attention : en localisation, la base doit déjà contenir une carte,
        # sinon le robot ne pourra jamais se localiser.
        DeclareLaunchArgument(
            'localization',
            default_value='false',
            description='true = load the saved map and localize in it; '
                        'false = mapping (adds to the database).'
        ),

        # localization_tags_only : avec localization:=true seulement.
        # La relocalisation se fait uniquement avec les AprilTags, sans
        # comparaison d'images caméra ni de proximité lidar. Ignoré en
        # cartographie.
        DeclareLaunchArgument(
            'localization_tags_only',
            default_value='false',
            description='With localization:=true: relocalize from AprilTags only '
                        '(no camera image matching, no lidar proximity). Ignored when mapping.'
        ),

        # grid_from_depth : source de la carte d'occupation (2D) générée par
        # RTAB-Map.
        #   false = lidar seulement (plan du lidar uniquement, comme sur main)
        #   true  = lidar + profondeur caméra : voit aussi les obstacles hors
        #           du plan du lidar (tables, étagères, objets en surplomb).
        DeclareLaunchArgument(
            'grid_from_depth',
            default_value='false',
            description='Occupancy grid source: false = lidar only (like main), '
                        'true = lidar + camera depth (sees tables, shelves, overhangs).'
        ),

        # database_path : chemin du fichier .db de RTAB-Map (la carte).
        # Par défaut maps/minos_sim_<world>.db (ex. minos_sim_office.db pour
        # world:=office) : une base par monde simulé, séparée de la base du
        # vrai robot pour ne pas mélanger les cartes réelles et simulées.
        DeclareLaunchArgument(
            'database_path',
            default_value=[os.path.join(MAPS_DIR, 'minos_sim_'), world, '.db'],
            description='RTAB-Map database for this simulated world '
                        '(kept separate from the real-robot database).'
        ),

        # initial_pose : en mode localisation seulement. Pose de départ du robot
        # dans le repère map, au format "x y z roll pitch yaw" (mètres,
        # radians). Vide = comportement par défaut de RTAB-Map (il attend de
        # reconnaître un endroit de la carte pour se localiser).
        DeclareLaunchArgument(
            'initial_pose',
            default_value='',
            description='Localization mode only: "x y z roll pitch yaw" of the '
                        'robot in the map frame at startup. Empty = RTAB-Map default.'
        ),

        # ------------------------------------------------------------------
        # Gazebo + robot_state_publisher + pont Gazebo/ROS
        #
        # Remplace les drivers réels : le lidar, la caméra, l'IMU et les
        # moteurs sont simulés par Gazebo (/scan, /depth_camera/*,
        # /imu/data, /cmd_vel -> /odom).
        # ------------------------------------------------------------------
        include_launch(
            'minos_description',
            'display.launch.py',
            {
                'use_sim_time': 'true',
                'world': world,
            },
        ),

        # ------------------------------------------------------------------
        # EKF
        #
        # /odom + /imu/data -> /odometry/filtered
        # L'EKF publie la TF odom -> base_footprint
        # ------------------------------------------------------------------
        include_launch(
            'minos_localization',
            'localization.launch.py',
            {
                'use_sim_time': 'true',
            },
        ),

        # ------------------------------------------------------------------
        # Téléopération + twist_mux
        #
        # twist_mux : /cmd_vel_joy, /cmd_vel_teleop, /cmd_vel_student,
        #             /cmd_vel_nav_safe -> /cmd_vel
        # teleop    : manette -> /cmd_vel_joy
        # ------------------------------------------------------------------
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

        # ------------------------------------------------------------------
        # Machine d'états simulée (sans PLC)
        #
        # Panneau RViz -> /robot_state, contrôle les verrous du twist_mux
        # ------------------------------------------------------------------
        Node(
            package='minos_hardware',
            executable='sim_state_machine',
            name='state_machine',
            output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(state_machine),
        ),

        # ------------------------------------------------------------------
        # RTAB-Map
        #
        # Utilise l'odométrie de l'EKF (/odometry/filtered).
        # RTAB-Map publie la TF map -> odom.
        # ------------------------------------------------------------------
        include_launch(
            'minos_rtabmap',
            'rtabmap_cam.launch.py',
            {
                'use_sim_time': 'true',
                'frame_id': 'base_footprint',

                # Cartographie vs localisation, et fichier de carte à utiliser
                'localization': localization,
                'localization_tags_only': localization_tags_only,
                'grid_from_depth': grid_from_depth,
                'database_path': database_path,
                'initial_pose': initial_pose,

                'visual_odometry': 'false',
                'odom_topic': '/odometry/filtered',

                'imu_topic': '/imu/data',

                # Topics de la caméra de profondeur simulée
                'rgb_topic': '/depth_camera/image_raw',
                'depth_topic': '/depth_camera/depth_image',
                'camera_info_topic': '/depth_camera/camera_info',

                'scan_topic': '/scan',
                'subscribe_scan': 'true',

                'map_frame_id': 'map',
                'publish_tf_map': 'true',

                # Interface graphique de RTAB-Map optionnelle.
                'rtabmap_viz': rtabmap_viz,

                # Empêche RTAB-Map de lancer un second RViz.
                'rviz': 'false',
            },
            condition=IfCondition(rtabmap),
        ),

        # ------------------------------------------------------------------
        # Nav2
        #
        # Reçoit aussi la profondeur de la caméra simulée : convertie en nuage
        # de points (/camera/obstacle_cloud) pour les obstacles caméra de la
        # costmap locale. Par défaut, ces topics pointent vers la RealSense
        # réelle, d'où la redirection vers /depth_camera/*.
        # ------------------------------------------------------------------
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

        # ------------------------------------------------------------------
        # RViz + voxel_cloud pour le nuage de points de la caméra
        # ------------------------------------------------------------------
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
