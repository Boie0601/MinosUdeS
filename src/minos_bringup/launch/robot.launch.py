import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Les maps utiliser sont définie ici.
# Créé automatiquement si absent (RTAB-Map ne crée pas les dossiers parents).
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
        # ------------------------------------------------------------------
        # Activation des sous-systèmes (true/false)
        # ------------------------------------------------------------------

        # navigation : lance Nav2 (planification + suivi de trajectoire).
        # Désactivé par défaut : à activer seulement une fois que les capteurs
        # et l'arbre TF ont été validés.
        DeclareLaunchArgument('navigation', default_value='false', description='Start Nav2 only after sensor/TF validation'),

        # teleop : lance minos_teleop/teleop.launch.py, c.-à-d. la manette
        # (joystick -> /cmd_vel_joy), un twist_mux propre au package teleop,
        # et publie /manuel_active = true.
        DeclareLaunchArgument('teleop', default_value='false'),

        # rtabmap : lance RTAB-Map (SLAM). C'est lui qui publie la TF map -> odom
        # et la carte d'occupation. Sans lui, pas de frame "map".
        DeclareLaunchArgument('rtabmap', default_value='true'),

        # lidar : lance le driver du RPLIDAR A2M12, qui publie /scan.
        DeclareLaunchArgument('lidar', default_value='true'),

        # camera : lance la caméra Intel RealSense D415 (couleur + profondeur
        # alignée), utilisée par RTAB-Map.
        DeclareLaunchArgument('camera', default_value='true'),

        # imu : lance la centrale inertielle TM151, qui publie /imu/data
        # (utilisée par l'EKF et RTAB-Map).
        DeclareLaunchArgument('imu', default_value='true'),

        # rtabmap_viz : ouvre l'interface graphique de RTAB-Map (debug du SLAM,
        # fermetures de boucle, etc.). Consomme des ressources, false par défaut.
        DeclareLaunchArgument('rtabmap_viz', default_value='false', description='Launch the RTAB-Map GUI (rtabmap_viz).'),

        # rtabmap_log_level : niveau de log du nœud rtabmap.
        #   warn  = silencieux (défaut)
        #   info  = une ligne de stats par mise à jour + messages de
        #           localisation / fermeture de boucle
        #   debug = très verbeux
        DeclareLaunchArgument(
            'rtabmap_log_level',
            default_value='warn',
            description='rtabmap node log level. warn = quiet; info = one stats line per '
                        'update plus localization/loop-closure messages; debug = very verbose.'
        ),
        # rviz : ouvre RViz (+ le nœud voxel_cloud pour afficher le nuage de
        # points de la caméra).
        DeclareLaunchArgument('rviz', default_value='false'),

        # twist_mux : lance le multiplexeur de commandes de vitesse
        # (config : minos_bringup/config/twist_mux.yaml).
        # Choisit, selon la priorité, une seule source parmi
        # /cmd_vel_joy, /cmd_vel_teleop, /cmd_vel_student et /cmd_vel_nav_safe,
        # et la republie sur /cmd_vel. Les verrous (/emergency_stop,
        # /block_stop, /block_autonome) peuvent bloquer les commandes.
        # Sans lui, aucune commande n'arrive au PLC.
        DeclareLaunchArgument('twist_mux', default_value='true'),

        # hardware : lance la communication avec le PLC (moteurs) et
        # l'odométrie des roues (/cmd_vel -> PLC, PLC -> /odom).
        # Mettre à false pour tester les capteurs sans piloter les moteurs.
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
        #
        # ------------------------------------------------------------------
        # Mode RTAB-Map et base de données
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
        # Par défaut maps/minos_real.db, séparé des bases de la simulation
        # pour ne pas mélanger les cartes réelles et simulées.
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.join(MAPS_DIR, 'minos_real.db'),
            description='RTAB-Map database for the real robot '
                        '(kept separate from the simulation databases).'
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
