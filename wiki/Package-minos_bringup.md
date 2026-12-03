# Package — minos_bringup

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle et points d’entrée

Launchs de haut niveau qui assemblent tous les autres packages.

| Launch | Usage |
|---|---|
| `robot.launch.py` | Robot réel |
| `sim.launch.py` | Simulation Gazebo |
| `rviz.launch.py` | RViz + nuage `/voxel_cloud` (inclus par les deux bringups) |
| `twist_mux.launch.py` | twist_mux (`config/twist_mux.yaml`, sortie `/cmd_vel`) |

Fichiers : `config/twist_mux.yaml` ([priorités et verrous](Commande-et-etats)), `rviz/minos.rviz`, `launch_robot_nav.sh` (bringup en localisation AprilTags + Nav2 dans deux terminaux), `ROBOT_LAUNCH_FLAGS.md` (résumé des options en anglais).

## Options de `robot.launch.py`

| Argument | Défaut | Effet |
|---|---|---|
| `lidar` | `true` | Lidar RPLIDAR A2M12 → `/scan` |
| `camera` | `true` | RealSense D415 (couleur + profondeur alignée) |
| `imu` | `true` | IMU TM151 → `/imu/data` |
| `hardware` | `true` | `plc_com`, `state_machine`, `motor_to_odom` |
| `twist_mux` | `true` | Multiplexeur des commandes → `/cmd_vel` |
| `teleop` | `false` | Manette (`minos_teleop/teleop.launch.py`) |
| `navigation` | `false` | Nav2, après validation des capteurs et TF |
| `rtabmap` | `true` | RTAB-Map (`/map`, TF `map → odom`) |
| `localization` | `false` | `true` = charger la carte sans la modifier |
| `localization_tags_only` | `false` | Avec `localization:=true` : relocalisation par AprilTags seulement |
| `grid_from_depth` | `false` | Carte 2D lidar + profondeur caméra |
| `database_path` | `~/Minos/src/minos_navigation/maps/minos_real.db` | Base RTAB-Map |
| `initial_pose` | `''` | `"x y z roll pitch yaw"` dans `map` (localisation) |
| `rtabmap_viz` | `false` | Interface RTAB-Map |
| `rtabmap_log_level` | `warn` | `info` = statistiques à chaque mise à jour |
| `rviz` | `false` | RViz + `/voxel_cloud` |

Toujours lancés : modèle et TF fixes (`minos_description/description.launch.py`) et EKF (`minos_localization`).

## Options de `sim.launch.py`

| Argument | Défaut | Effet |
|---|---|---|
| `world` | `office` | Monde de `minos_description/world/` (sans `.sdf`) |
| `twist_mux` | `true` | Multiplexeur → `/cmd_vel` (Gazebo) |
| `state_machine` | `true` | `sim_state_machine` (modes depuis le panneau RViz) |
| `teleop` | `false` | Manette |
| `navigation` | `true` | Nav2 (avec les topics caméra simulée) |
| `rtabmap` | `true` | RTAB-Map |
| `main_rviz` | `true` | RViz |
| `rtabmap_viz` | `false` | Interface RTAB-Map |
| `localization`, `localization_tags_only`, `grid_from_depth`, `initial_pose` | comme le réel | |
| `database_path` | `~/Minos/src/minos_navigation/maps/minos_sim_<world>.db` | Une base par monde |

Toujours lancés : Gazebo + modèle + pont (`minos_description/display.launch.py`) et EKF.

## Exemples

```bash
ros2 launch minos_bringup robot.launch.py rtabmap_viz:=true                       # cartographier
ros2 launch minos_bringup robot.launch.py localization:=true navigation:=true      # naviguer
ros2 launch minos_bringup sim.launch.py world:=box_large                           # simulation
```

## Dépendances

`minos_description`, `minos_localization`, `minos_navigation`, `minos_teleop`, `minos_rtabmap`, `minos_hardware`, `rviz2`, `twist_mux`, `rtabmap_util`.
