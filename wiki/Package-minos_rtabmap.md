# Package — minos_rtabmap

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Lance RTAB-Map (`rtabmap_slam/rtabmap`) pour la cartographie et la localisation, et en option `rtabmap_viz`. Un seul launch : `rtabmap.launch.py` (adapté du launch officiel). Les réglages du SLAM sont dans `config/rtabmap.yaml`. Guides : [SLAM](SLAM-et-cartes), [Localisation](Localisation), [Caméra et AprilTags](Camera-et-ICP).

## Circuit de données

| Entrée | Topic (réel) |
|---|---|
| Image couleur / profondeur / CameraInfo | `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` |
| Scan | `/scan` |
| Odométrie | `/odometry/filtered` |
| IMU | `/imu/data` |

Sorties : `/map`, TF `map → odom`, base `.db`.

## Arguments principaux

| Argument | Défaut | Effet |
|---|---|---|
| `localization` | `false` | Mode localisation (`Mem/IncrementalMemory=false`) |
| `localization_tags_only` | `false` | Avec `localization` : AprilTags seulement (`Kp/MaxFeatures=-1`, `RGBD/ProximityBySpace=false`) |
| `tags_only_angular_variance` | `0.1` | `Marker/VarianceAngular` dans ce mode |
| `grid_from_depth` | `false` | `Grid/Sensor` 0 (scan) ou 2 (scan + profondeur) |
| `database_path` | `~/Minos/src/minos_navigation/maps/minos_real.db` | Base |
| `rtabmap_params` | `config/rtabmap.yaml` | Fichier de réglages |
| `initial_pose` | `''` | Pose initiale en localisation |
| `frame_id` | `base_footprint` | Repère du robot |
| `odom_topic` | `/odometry/filtered` | Odométrie |
| `visual_odometry` | `false` | Odométrie visuelle RTAB-Map (désactivée) |
| `subscribe_scan` / `scan_topic` | `true` / `/scan` | Scan |
| `rtabmap_viz` | `false` | Interface graphique |
| `args` (ou `rtabmap_args`) | `''` | Options RTAB-Map, ex. `-d` = supprimer la base au démarrage |
| `log_level` | `info` | Niveau de log (les bringups passent `warn` en réel) |

`args`/`rtabmap_args` ne sont pas transmis par les bringups : lancer `minos_rtabmap` seul pour les utiliser.

## Réglages clés (`config/rtabmap.yaml`)

| Groupe | Réglages |
|---|---|
| AprilTags | `RGBD/MarkerDetection: true`, dictionnaire 36h11, 0,108 m, portée 2 m |
| Recalage | `Reg/Strategy: 2` (visuel puis ICP sur le scan), `Reg/Force3DoF: true` |
| Proximité lidar | `RGBD/ProximityBySpace: true`, `RGBD/ProximityPathMaxNeighbors: 10` |
| Fermetures de boucle | `Rtabmap/LoopThr: 0.11`, `Kp/MaxFeatures: 1000`, `Vis/MinInliers: 20` |
| ICP | voxel 0,05 m, correspondance 0,15 m, point-à-plan |
| Grille | cellule 0,05 m, portée 5 m, sol < 0,05 m, obstacles < 0,5 m |

Liste complète : `rtabmap-console --params`.
