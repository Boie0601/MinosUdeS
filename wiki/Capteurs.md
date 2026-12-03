# Capteurs réels et simulés

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Chaque capteur peut être désactivé dans le bringup réel (`lidar:=false`, `camera:=false`, `imu:=false`) pour le tester seul.

## Lidar RPLIDAR A2M12

Le bringup lance `sllidar_a2m12_launch.py` : `/dev/ttyUSB0`, 256000 bauds, frame `lidar_link`, compensation angulaire. Publie `/scan`. (`scan_mode` est déclaré mais pas transmis au nœud.) Services `/start_motor` et `/stop_motor` (`std_srvs/srv/Empty`).

```bash
ros2 launch sllidar_ros2 sllidar_a2m12_launch.py serial_port:=/dev/ttyUSB0
```

Simulation : lidar GPU 10 Hz, 360 points, portée 0,12 à 3,5 m, bruit 0,01 m.

## Caméra RealSense D415

Le package `realsense_d415` lance le pilote `realsense2_camera` (namespace et nom `camera`, d’où `/camera/camera/...`). Défauts : couleur et profondeur 640×480 à 30 Hz. Le bringup ajoute `enable_sync`, `align_depth.enable` et `publish_tf`.

```bash
ros2 launch realsense_d415 rs_launch.py align_depth.enable:=true enable_sync:=true
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
```

Un câble ou port USB 2 peut causer des « frames timeout » : utiliser un port USB 3.

Simulation : caméra RGB-D 640×480 à 5 Hz, champ de vision 60°, portée 0,05 à 3,0 m.

## IMU TransducerM TM151

Le dossier `imu` installe le package **`tm_imu`** (exécutable `transducer_m_imu`) : `/dev/ttyACM0`, 115200 bauds, frame `imu_link`, lecture toutes les 5 ms. Publie `/imu/data` (remappé), `/imu_data_mag` et `/imu_data_rpy`. Sa TF est désactivée : la pose vient du modèle (`roll: 3.14159`, IMU montée à l’envers). Configuration du capteur : [Configuration de l'IMU](Configuration-IMU).

```bash
ros2 launch tm_imu imu.launch.py
ros2 topic echo /imu/data --once
```

Simulation : IMU 100 Hz sur le topic Gazebo `/demo/imu`, ponté vers `/imu/data`.

## Correspondance réel / simulation

| Donnée | Réel | Simulation |
|---|---|---|
| Scan | `/scan`, `lidar_link` | `/scan`, `lidar_link` |
| IMU | `/imu/data`, `imu_link` | `/imu/data`, `imu_link` |
| RGB | `/camera/camera/color/image_raw` | `/depth_camera/image_raw` |
| Profondeur | `/camera/camera/aligned_depth_to_color/image_raw` | `/depth_camera/depth_image` |
| CameraInfo | `/camera/camera/color/camera_info` | `/depth_camera/camera_info` |
| Nuage RViz | `/voxel_cloud` | `/voxel_cloud` |
