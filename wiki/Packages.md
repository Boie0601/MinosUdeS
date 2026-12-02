# Index des packages

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Packages ROS présents

| Package | Dossier | Build | Rôle |
|---|---|---|---|
| [tm_imu](Package-tm_imu) | `src/imu` | `ament_cmake` | Pilote de l'IMU TransducerM TM151 |
| [minos_bringup](Package-minos_bringup) | `src/minos_bringup` | `ament_python` | Launchs principaux réel/simulation, twist_mux, RViz |
| [minos_demos](Package-minos_demos) | `src/minos_demos` | `ament_python` | Démo aller-retour avec le bras UR |
| [minos_description](Package-minos_description) | `src/minos_description` | `ament_python` | Modèle URDF, poses des capteurs, mondes Gazebo |
| [minos_hardware](Package-minos_hardware) | `src/minos_hardware` | `ament_python` | PLC, machine d’états, odométrie des roues, clavier |
| [minos_interfaces](Package-minos_interfaces) | `src/minos_interfaces` | `ament_cmake` | Messages `MotorState` et `StateInfo` |
| [minos_localization](Package-minos_localization) | `src/minos_localization` | `ament_python` | EKF (`robot_localization`) |
| [minos_navigation](Package-minos_navigation) | `src/minos_navigation` | `ament_python` | Nav2 et dossier des cartes |
| [minos_rtabmap](Package-minos_rtabmap) | `src/minos_rtabmap` | `ament_python` | SLAM et localisation RTAB-Map |
| [minos_rviz_panel](Package-minos_rviz_panel) | `src/minos_rviz_panel` | `ament_cmake` | Panneau RViz (modes et limite de vitesse) |
| [minos_teleop](Package-minos_teleop) | `src/minos_teleop` | `ament_cmake` | Manette (joy + teleop_twist_joy) |
| [realsense_d415](Package-realsense_d415) | `src/realsense_d415` | `ament_python` | Launch de la caméra RealSense D415 |
| [sllidar_ros2](Package-sllidar_ros2) | `src/sllidar_ros2` | `ament_cmake` | Pilote du lidar SLAMTEC RPLIDAR A2M12 |

## Dossiers hors packages

- `src/RTDE_ROS2_Publisher` : référence Git (sous-module) vers le paquet `ur_rtde_publisher` utilisé par [minos_demos](Package-minos_demos). Le dépôt ne contient pas de `.gitmodules` : le dossier est vide après un clone. Voir [Installation](Installation-Minos).
- `mecanique/`, `Plan Électrique/`, `media/`, `Web/` : fichiers mécaniques, électriques et images, sans code ROS.

Pour les relations entre packages : [Architecture](Architecture). Pour les arguments : [Référence des launchs](Reference-launchs).
