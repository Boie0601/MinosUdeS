# Référence des launchs et arguments

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Pour la liste exacte sur la machine : `ros2 launch PACKAGE FICHIER --show-args`.

## minos_bringup

| Launch | Arguments (défaut) |
|---|---|
| `robot.launch.py` | `lidar` `camera` `imu` `hardware` `twist_mux` `rtabmap` (`true`); `teleop` `navigation` `rviz` `rtabmap_viz` `localization` `localization_tags_only` `grid_from_depth` (`false`); `database_path` (`~/Minos/src/minos_navigation/maps/minos_real.db`); `initial_pose` (`''`); `rtabmap_log_level` (`warn`) |
| `sim.launch.py` | `world` (`office`); `twist_mux` `state_machine` `navigation` `rtabmap` `main_rviz` (`true`); `teleop` `rtabmap_viz` `localization` `localization_tags_only` `grid_from_depth` (`false`); `database_path` (`.../maps/minos_sim_<world>.db`); `initial_pose` (`''`) |
| `rviz.launch.py` | `use_sim_time` (`false`), `rviz_cfg` (`minos.rviz`), `voxel_cloud` (`true`), `rgb_topic` `depth_topic` `camera_info_topic` (RealSense), `namespace` (`navigation`), `use_namespace` (`false`) |
| `twist_mux.launch.py` | `use_sim_time` (`false`), `config` (`config/twist_mux.yaml`) |

Description détaillée : [minos_bringup](Package-minos_bringup).

## minos_description

| Launch | Arguments (défaut) |
|---|---|
| `description.launch.py` | `use_sim_time` (`false`), `model` (Xacro installé) |
| `display.launch.py` | `use_sim_time` (`True`), `model`, `world` (`office`) |

## minos_hardware

| Launch | Arguments |
|---|---|
| `hardware.launch.py` | Aucun (lance `plc_com`, `state_machine`, `motor_to_odom`) |

## minos_localization

| Launch | Arguments (défaut) |
|---|---|
| `localization.launch.py` | `use_sim_time` (`false`) |

## minos_navigation

| Launch | Arguments (défaut) |
|---|---|
| `navigation.launch.py` | `use_sim_time` (`false`), `params_file` (`config/nav2_params.yaml`), `autostart` (`true`), `use_composition` (`False`), `container_name` (`nav2_container`), `use_respawn` (`False`), `log_level` (`info`), `namespace` (`''`), `camera_obstacles` (`true`), `depth_topic`, `depth_camera_info_topic` |

## minos_rtabmap

| Launch | Arguments principaux (défaut) |
|---|---|
| `rtabmap.launch.py` | `localization` `localization_tags_only` `grid_from_depth` `rtabmap_viz` `visual_odometry` (`false`); `database_path` (`.../maps/minos_real.db`); `rtabmap_params` (`config/rtabmap.yaml`); `frame_id` (`base_footprint`); `odom_topic` (`/odometry/filtered`); `rgb_topic` `depth_topic` `camera_info_topic` (RealSense); `scan_topic` (`/scan`); `imu_topic` (`/imu/data`); `initial_pose` (`''`); `args` (`''`); `log_level` (`info`); `use_sim_time` (`false`) |

Les autres arguments (stéréo, compression, QoS, GPS, etc.) viennent du launch officiel RTAB-Map. Description : [minos_rtabmap](Package-minos_rtabmap).

## minos_teleop

| Launch | Arguments (défaut) |
|---|---|
| `joystick.launch.py` | `use_sim_time` (`false`) |
| `teleop.launch.py` | Aucun (passe `use_sim_time:=true` au joystick) |

## minos_demos

| Launch | Arguments (défaut) |
|---|---|
| `minos_ur.launch.py` | `robot_ip` (`10.71.30.63`) |

## Capteurs

| Launch | Arguments utilisés par Minos |
|---|---|
| `tm_imu/imu.launch.py` | Aucun (paramètres dans `config/params.yaml`) |
| `realsense_d415/rs_launch.py` | `enable_color`, `enable_depth`, `enable_sync`, `align_depth.enable`, `publish_tf`, profils (voir [realsense_d415](Package-realsense_d415)) |
| `sllidar_ros2/sllidar_a2m12_launch.py` | `serial_port` (`/dev/ttyUSB0`), `serial_baudrate` (`256000`), `frame_id` (`lidar_link`), `angle_compensate` (`true`), `inverted` (`false`) |

## Arguments non transmis par les bringups

Les bringups ne transmettent à leurs sous-launchs que les arguments listés ci-dessus. Par exemple, `rtabmap_args:=-d` passé à `robot.launch.py` n’a **aucun effet** : pour supprimer la base au démarrage, lancer `minos_rtabmap` seul ou changer `database_path`.
