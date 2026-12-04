# Minos [![ROS Package Index](https://img.shields.io/ros/v/jazzy/vision_msgs?style=flat&logo=ros&logoColor=%2322314E)](https://docs.ros.org/en/jazzy/) [![Static Badge](https://img.shields.io/badge/Ubuntu-Ver?style=flat&logo=ubuntu&logoColor=%23E95420)](https://ubuntu.com/blog/tag/ubuntu-24-04-lts)

Une plateforme AMR (**A**utonomous **M**obile **R**obot) éducative conçue pour être entièrement personnalisable, elle offre au corps professoral la possibilité de modifier sa configuration au gré des objectifs d'apprentissage de leurs cours.

<p align="center">
    <img src="media/Minos.PNG" alt="GitHub centered image" />
</p>

# Structure du répertoire
- **Hardware :** Documentation et fichiers du matériel (mécanique et électrique).
- **Media :** Images utilisées dans la documentation.
- **src :** Fichier source du logiciel de Minos.

## Code source (`src/`)

| Package ou dossier | Rôle |
| --- | --- |
| `minos_bringup` | Launchs principaux pour le robot réel et la simulation, configuration de `twist_mux` et RViz |
| `minos_demos` | Démonstrations, dont un aller-retour avec le bras UR |
| `minos_description` | Modèle URDF, poses des capteurs et mondes Gazebo |
| `minos_hardware` | Communication avec le PLC, machine d'états, odométrie des roues et contrôle au clavier |
| `minos_interfaces` | Interfaces ROS personnalisées (`MotorState` et `StateInfo`) |
| `minos_localization` | Configuration de l'EKF avec `robot_localization` |
| `minos_navigation` | Configuration Nav2 et cartes |
| `minos_rtabmap` | SLAM et localisation avec RTAB-Map |
| `minos_rviz_panel` | Panneau RViz pour les modes et la limite de vitesse |
| `minos_teleop` | Téléopération par manette |
| `imu` (`tm_imu`) | Pilote de l'IMU TransducerM TM151 |
| `realsense_d415` | Launch de la caméra RealSense D415 |
| `sllidar_ros2` | Pilote du lidar SLAMTEC RPLIDAR A2M12 |
| `RTDE_ROS2_Publisher` | Dépendance utilisée par `minos_demos` pour le bras UR |

Pour le détail des packages et de leurs responsabilités, consulter l'[index des packages](wiki/Packages.md).

# L'équipe

- Émile Bois
- Xavier Bourget
- Simon Gariépy
- Thomas Giroux
- Simon Lamontagne
- Samuel Langevin
- Loïc Legault
- Thomas Maher


# Nos partenaires

<p align="center">
  <img width="1798" height="381" alt="image" src="https://github.com/user-attachments/assets/18e956fc-6677-4663-b5ad-21740950615a" />

</p>
