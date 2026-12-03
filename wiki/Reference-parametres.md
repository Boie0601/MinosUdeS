# Référence des paramètres et bridges

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Fichiers de configuration actifs. Pour les valeurs effectives : `ros2 param dump /NOEUD`.

| Fichier | Nœud(s) | Détails |
|---|---|---|
| `src/imu/config/params.yaml` | `tm_imu` | Port, débit, frame ([tm_imu](Package-tm_imu)) |
| `src/minos_bringup/config/twist_mux.yaml` | `twist_mux` | Sources et verrous ([Commande et états](Commande-et-etats)) |
| `src/minos_description/config/bridge_config.yaml` | `ros_gz_bridge` | Topics pontés ([minos_description](Package-minos_description)) |
| `src/minos_description/config/sensors_pose.yaml` | Xacro | Poses des capteurs ([Modèle](Mondes-et-modele)) |
| `src/minos_localization/config/ekf.yaml` | `ekf_filter_node` | Fusion ([TF et EKF](TF-et-odometrie)) |
| `src/minos_navigation/config/nav2_params.yaml` | Nav2 | ([Navigation](Navigation)) |
| `src/minos_rtabmap/config/rtabmap.yaml` | `rtabmap` | SLAM, AprilTags, grille ([minos_rtabmap](Package-minos_rtabmap)) |
| `src/minos_teleop/config/joystick.yaml` | `joy_node`, `teleop_node` | Manette ([Téléopération](Teleoperation)) |
| `src/realsense_d415/config/global_settings.yaml` | Launch RealSense | `use_lifecycle_node: false` |
| `src/minos_hardware/minos_hardware/config/constants.py` | Nœuds `minos_hardware` | Géométrie, moteurs, limites de vitesse |

`src/minos_teleop/config/twist_mux.yaml` existe encore mais n’est chargé par aucun launch.

## twist_mux (`minos_bringup/config/twist_mux.yaml`)

| Entrée | Topic | Priorité | Timeout |
|---|---|---:|---:|
| joystick | `/cmd_vel_joy` | 100 | 0,2 s |
| keyboard | `/cmd_vel_teleop` | 90 | 0,5 s |
| student_code | `/cmd_vel_student` | 20 | 0,5 s |
| navigation | `/cmd_vel_nav_safe` | 10 | 0,5 s |
| verrou emergency_stop | `/emergency_stop_lock` | 200 | 0 |
| verrou block_stop | `/block_stop` | 190 | 0 |
| verrou block_autonome | `/block_autonome` | 85 | 0 |

`use_stamped: False` : toutes les commandes sont des `geometry_msgs/Twist`.

## EKF (`minos_localization/config/ekf.yaml`)

| Paramètre | Valeur |
|---|---|
| `frequency` / `sensor_timeout` | 30 Hz / 0,1 s |
| `two_d_mode`, `publish_tf`, `publish_acceleration` | `true` |
| `map_frame` / `odom_frame` / `world_frame` / `base_link_frame` | `map` / `odom` / `odom` / `base_footprint` |
| `odom0` | `/odom` : vx, vy |
| `odom1` | `/icp_odom` : vx, vy, vyaw (sans producteur) |
| `imu0` | `/imu/data` : yaw, vyaw; `imu0_remove_gravitational_acceleration: true` |

## Manette (`minos_teleop/config/joystick.yaml`)

| Paramètre | Valeur |
|---|---|
| `joy_node` : `device_id`, `deadzone`, `autorepeat_rate` | 0, 0,05, 20 Hz |
| `axis_linear.x` / `scale_linear.x` (turbo) | 1 / 0,5 (0,5) |
| `axis_angular.yaw` / `scale_angular.yaw` (turbo) | 0 / −0,5 (−1,0) |
| `enable_button` / `enable_turbo_button` | 4 (LB) / 5 (RB) |
| `require_enable_button`, `inverted_reverse` | `true`, `true` |

## Nav2 et RTAB-Map

Les valeurs clés sont dans [Navigation](Navigation) et [minos_rtabmap](Package-minos_rtabmap). Les fichiers YAML sont commentés en détail.
