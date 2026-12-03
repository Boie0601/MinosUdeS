# Prérequis et conventions

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Plateforme visée

Le projet est basé sur **ROS 2 Jazzy** sur **Ubuntu 24.04 Noble**, avec **Gazebo Harmonic** pour la simulation. L'installation de ROS peut se faire avec [Installer ROS 2](Installation-ROS2) ou les [instructions officielles](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

La simulation demande un environnement graphique avec accélération 3D (lidar GPU et caméra rendus par Gazebo). Sur le robot réel, RViz peut tourner sur un autre ordinateur : [Réseau](Reseau-et-materiel).

Le workspace doit être cloné dans **`~/Minos`** : les launchs enregistrent les cartes dans `~/Minos/src/minos_navigation/maps` (chemin codé en dur).

## Dépendances

Une bonne connaissance des bases de ROS 2 est fortement recommandée : les principes de base et les packages externes ne sont pas expliqués ici. [Sources officielles](Sources-officielles).

| Nom | Description |
|---|---|
| [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/index.html) | Intergiciel de toute la partie logicielle |
| [Nav2](https://docs.nav2.org/) | Navigation autonome |
| [RTAB-Map](https://introlab.github.io/rtabmap/) | Cartographie et localisation (SLAM) |
| [robot_localization](https://docs.ros.org/en/jazzy/p/robot_localization/) | EKF qui filtre l'odométrie |
| [joy](https://index.ros.org/p/joy/) / [teleop_twist_joy](https://index.ros.org/p/teleop_twist_joy/) | Lecture de la manette |
| [twist_mux](https://index.ros.org/p/twist_mux/) | Sélection entre plusieurs sources de commandes de vitesse |
| [realsense2_camera](https://github.com/realsenseai/realsense-ros) | Pilote de la caméra RealSense D415 |
| [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/getstarted/) | Simulation du robot |
| [ur_robot_driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver) | Bras UR, seulement pour la [démo](Exploration-et-demo) |

## Vérifier la machine

```bash
lsb_release -a
uname -m
locale
echo "$ROS_DISTRO"
```

Attendu : Ubuntu 24.04, locale UTF-8 et `jazzy` après sourcing. Ne pas sourcer une autre distribution ROS dans le même terminal.
