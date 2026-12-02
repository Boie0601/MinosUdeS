# Architecture logicielle et circulation des données

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Les couches du système

| Couche | Packages | Responsabilité |
| --- | --- | --- |
| Assemblage | `minos_bringup` | Lancer le robot réel ou la simulation, twist_mux, RViz |
| Modèle et simulation | `minos_description` | URDF, TF fixes, poses des capteurs, Gazebo et pont ROS–Gazebo |
| Acquisition réelle | `realsense_d415`, `tm_imu`, `sllidar_ros2` | Images RGB-D, IMU, scan lidar |
| Bas niveau | `minos_hardware`, `minos_interfaces`, `minos_teleop` | TCP avec le PLC, machine d’états, odométrie des roues, clavier, manette |
| Estimation locale | `minos_localization` | EKF, `/odometry/filtered` et TF `odom → base_footprint` |
| Carte et correction globale | `minos_rtabmap` | SLAM RTAB-Map, `/map` et TF `map → odom` |
| Navigation | `minos_navigation` | Nav2 : planifier, suivre, lisser et filtrer les commandes |
| Interaction | `minos_rviz_panel` | Panneau RViz : modes et limite de vitesse |
| Démonstration | `minos_demos` | Aller-retour Nav2 coordonné avec un bras UR |

## Architecture ROS

```mermaid
flowchart TD
  plc_com_out(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_hardware'>plc_com</a>"]) --> motor_msg("/motor_left_state /motor_right_state")
  motor_msg --> Wheels(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_hardware'>motor_to_odom</a>"])
  Wheels --> Odom["/odom"]
  imu(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-tm_imu'>IMU</a>"]) --> IMU_tp["/imu/data"]
  IMU_tp --> EKF(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_localization'>EKF</a>"])
  Odom --> EKF
  EKF --> Filtered["/odometry/filtered"]
  lidar(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-sllidar_ros2'>Lidar</a>"]) --> Scan["/scan"]
  Filtered --> SLAM(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_rtabmap'>RTAB-Map</a>"])
  Scan --> SLAM
  IMU_tp --> SLAM
  RGBD(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-realsense_d415'>Caméra RGB-D</a>"]) --> SLAM
  SLAM --> Map["/map et TF map → odom"]
  Map --> Nav(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_navigation'>Nav2</a>"])
  Filtered --> Nav
  Scan --> Nav
  Nav --> Nav_cmd["/cmd_vel_nav_safe"]
  Nav_cmd --> mux(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Commande-et-etats'>twist_mux</a>"])
  key(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Teleoperation'>Clavier</a>"]) --> key_cmd["/cmd_vel_teleop"]
  key_cmd --> mux
  joy(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_teleop'>Manette</a>"]) --> joy_cmd["/cmd_vel_joy"]
  joy_cmd --> mux
  stu(["Code étudiant"]) --> stu_cmd["/cmd_vel_student"]
  stu_cmd --> mux
  mux --> cmd_vel["/cmd_vel"]
  cmd_vel --> sm(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Commande-et-etats'>state_machine</a>"])
  sm --> sm_cmd["/cmd_vel_state_mach"]
  sm_cmd --> plc_com(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_hardware'>plc_com</a>"])
  cmd_vel --> gz(["<a href='https://github.com/Boie0601/MinosUdeS/wiki/Package-minos_description'>Simulation Gazebo</a>"])
```

Plusieurs sources de commandes de vitesse (manette, clavier, code étudiant, Nav2) passent par le `twist_mux`, qui garde la plus prioritaire. Sur le robot réel, la machine d’états ne transmet la commande au PLC que dans un mode autorisé; en simulation, `/cmd_vel` va directement au plugin DiffDrive de Gazebo et l'autorisation se fait par les verrous du mux.

Nav2 utilise l’odométrie filtrée par l’EKF (roues + IMU), la carte et la TF `map → odom` de RTAB-Map, et le scan pour les obstacles. [Le panneau RViz](Package-minos_rviz_panel) affiche l’état du robot, permet de changer de mode et de régler la limite de vitesse.

## Réel et simulation

| Fonction | Simulation (`sim.launch.py`) | Robot réel (`robot.launch.py`) |
| --- | --- | --- |
| Temps | `/clock`, `use_sim_time=true` | Temps système |
| Actionneurs | Plugin Gazebo DiffDrive sur `/cmd_vel` | PLC via TCP (`plc_com`) |
| `/odom`, `/joint_states` | Gazebo puis pont | `motor_to_odom` |
| RGB-D | `/depth_camera/...` | `/camera/camera/...` |
| IMU | `/demo/imu` (Gazebo) → `/imu/data` | Pilote TM151 remappé vers `/imu/data` |
| Machine d’états | `sim_state_machine` (sans PLC) | `state_machine` (avec PLC) |
| twist_mux | `twist_mux=true` | `twist_mux=true` |
| RTAB-Map | Actif par défaut | Actif par défaut |
| Nav2 | Actif par défaut | Inactif par défaut |
| RViz | `main_rviz=true` | `rviz=false` |
