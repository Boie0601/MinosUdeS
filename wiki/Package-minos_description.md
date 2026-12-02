# Package — minos_description

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Modèle du robot (Xacro), poses des capteurs, mondes Gazebo et pont ROS–Gazebo. Détails : [Modèle et mondes](Mondes-et-modele).

## Launchs

| Launch | Arguments (défaut) | Lance |
|---|---|---|
| `description.launch.py` | `use_sim_time` (`false`), `model` (Xacro installé) | robot_state_publisher (robot réel) |
| `display.launch.py` | `use_sim_time` (`True`), `model`, `world` (`office`) | Client et serveur Gazebo, robot_state_publisher, pont `ros_gz_bridge`, spawn du modèle `minos` à (1,0; −0,5; 0,65) |

## Fichiers

| Fichier | Contenu |
|---|---|
| `minos_description/description/minos_urdf/robot.urdf.xacro` | Modèle (seule copie), plugins Gazebo DiffDrive et JointStatePublisher |
| `minos_description/description/minos_urdf/assets/` | Maillages STL du robot |
| `config/sensors_pose.yaml` | Poses et activation du lidar, de la caméra et de l’IMU |
| `config/bridge_config.yaml` | Topics pontés Gazebo ↔ ROS |
| `world/*.sdf` | `office`, `my_world`, `box_medium`, `box_large` |
| `meshes/` | Ressources des mondes (murs NIST, bureau, accessoires) |

## Pont Gazebo ↔ ROS

| ROS | Gazebo | Sens |
|---|---|---|
| `/clock`, `/odom`, `/joint_states`, `/scan`, `/scan/points` | mêmes noms | GZ → ROS |
| `/imu/data` | `/demo/imu` | GZ → ROS |
| `/depth_camera/image_raw` | `/depth_camera/image` | GZ → ROS |
| `/depth_camera/depth_image`, `/depth_camera/camera_info`, `/depth_camera/points` | mêmes noms | GZ → ROS |
| `/cmd_vel` | `/cmd_vel` | ROS → GZ |

## Vérifier

```bash
ros2 launch minos_description display.launch.py --show-args
ros2 topic echo /robot_description --once | head
```
