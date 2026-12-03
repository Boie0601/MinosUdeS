# Caméra, AprilTags et fusion EKF

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

> L’odométrie ICP (`icp_odometry`, `/icp_odom`) et la variante `rtabmap_cam.launch.py` ont été retirées du code. RTAB-Map utilise maintenant l’odométrie de l’EKF (roues + IMU) et un seul launch, `minos_rtabmap/rtabmap.launch.py`.

## Rôle de chaque capteur

| Fonction | Données | Où |
|---|---|---|
| Odométrie locale | `/odom` (roues) + `/imu/data` | EKF → `/odometry/filtered` |
| Fermetures de boucle visuelles | RGB + profondeur + CameraInfo | RTAB-Map (`Kp/*`, `Vis/*`) |
| Vérification géométrique | `/scan` | RTAB-Map, ICP interne (`Reg/Strategy: 2`) |
| Repères AprilTag | Image couleur | RTAB-Map (`RGBD/MarkerDetection`) |
| Carte d’occupation 2D | `/scan`, et la profondeur si `grid_from_depth:=true` | RTAB-Map → `/map` |

L’odométrie visuelle de RTAB-Map (`visual_odometry`) est désactivée dans les deux bringups. Caméra active ne signifie donc pas odométrie visuelle.

```mermaid
flowchart TD
  Wheels["/odom roues"] --> EKF["EKF"]
  IMU["/imu/data"] --> EKF
  EKF --> Filtered["/odometry/filtered + TF odom → base_footprint"]
  Filtered --> SLAM["RTAB-Map"]
  RGBD["RGB-D"] --> SLAM
  Scan["/scan"] --> SLAM
  SLAM --> Map["/map + TF map → odom"]
```

## AprilTags

RTAB-Map détecte lui-même les AprilTags (OpenCV, sans nœud supplémentaire) et les ajoute au graphe comme repères. Réglages dans `minos_rtabmap/config/rtabmap.yaml` :

| Paramètre | Valeur | Remarque |
|---|---|---|
| `Marker/Dictionary` | 20 | Famille 36h11 |
| `Marker/Length` | 0,108 m | Côté du carré noir mesuré |
| `Marker/Lengths` | `"1:586 0.108"` | Garder la même taille que `Marker/Length` |
| `Marker/MaxRange` | 2,0 m | Tags plus loin ignorés |
| `Marker/VarianceAngular` | 0,01 | L’orientation du tag corrige aussi le cap |

Le tag **0 est invalide** (RTAB-Map exige un ID > 0). Après un changement de taille ou l’ajout de tags, refaire la carte. Les tags sont optionnels en cartographie, mais nécessaires pour `localization_tags_only:=true` ([Localisation](Localisation)).

## Profils

| Profil | Commande |
|---|---|
| Réel par défaut (caméra + lidar) | `ros2 launch minos_bringup robot.launch.py` |
| Carte incluant les obstacles vus par la caméra | `... grid_from_depth:=true` |
| Réel sans pilote caméra | `... camera:=false` (RTAB-Map attend alors les images; préférer `rtabmap:=false` pour un essai capteurs) |

## Vérifier

```bash
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
ros2 param get /rtabmap Reg/Strategy
ros2 param get /rtabmap Grid/Sensor
ros2 param get /ekf_filter_node odom0
ros2 topic hz /odometry/filtered
```

Pour voir les tags, les fermetures de boucle et le graphe : `rtabmap_viz:=true`.

Sources : `minos_rtabmap/launch/rtabmap.launch.py`, `minos_rtabmap/config/rtabmap.yaml`, `minos_localization/config/ekf.yaml`.
