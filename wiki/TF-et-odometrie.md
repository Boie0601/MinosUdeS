# Repères TF, odométrie et EKF

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Responsabilité de chaque transformation

| Transformation | Publiée par | Utilité |
|---|---|---|
| `map → odom` | RTAB-Map | Corriger la dérive avec la carte |
| `odom → base_footprint` | EKF `robot_localization` | Estimation locale continue |
| `base_footprint → base_link` | robot_state_publisher | `base_link` à 0,236874 m du sol |
| `base_link → chassis_link` | robot_state_publisher | Repère CAO Onshape (rotation −90° en z) |
| `base_link → lidar_link / camera_link / imu_link` | robot_state_publisher | Poses de `sensors_pose.yaml` |
| `camera_link → repères internes RealSense` | Pilote RealSense (`publish_tf=true`) | Repères optiques réels |
| `chassis_link → roue / roue_2` | robot_state_publisher via `/joint_states` | Rotation des roues |

Ni Gazebo, ni `motor_to_odom`, ni le pilote IMU ne publient de TF : seul l’EKF publie `odom → base_footprint`.

```mermaid
flowchart TD
  Map["map"] --> Odom["odom"]
  Odom --> Foot["base_footprint"]
  Foot --> Base["base_link"]
  Base --> Chassis["chassis_link"]
  Base --> Lidar["lidar_link"]
  Base --> Camera["camera_link"]
  Base --> IMU["imu_link"]
  Camera --> Optical["camera_optical_frame"]
  Chassis --> Left["roue_2 (gauche)"]
  Chassis --> Right["roue (droite)"]
```

## Géométrie configurée

| Paramètre | Valeur | Fichiers (à garder identiques) |
|---|---|---|
| Rayon de roue | 0,04931 m | `robot.urdf.xacro`, `minos_hardware/config/constants.py` |
| Entraxe | 0,334 m | Mêmes fichiers |
| Rapport de réduction | 6 | `constants.py` |
| Paires de pôles moteur | 14 | `constants.py` |
| Empreinte Nav2 | 0,6 × 0,4 m + marges | `nav2_params.yaml` (`robot_footprint`) |

## Odométrie des roues (réel)

$$
\omega_{roue}=\frac{ERPM}{14\times6}\frac{2\pi}{60},\quad
v_{roue}=r\,\omega_{roue},\quad
v=\frac{v_D+v_G}{2},\quad \dot\psi=\frac{v_D-v_G}{L}
$$

`motor_to_odom` intègre la pose à 100 Hz et publie `/odom` (`odom → base_footprint` dans l’en-tête) et `/joint_states` (`roue_2_joint` gauche, `roue_1_joint` droite). Si un retour moteur manque depuis plus de 0,2 s, la vitesse est considérée nulle.

## Ce que fusionne l’EKF

Ordre des vecteurs : `x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az`.

| Entrée | Composantes utilisées |
|---|---|
| `odom0 = /odom` | vx, vy |
| `imu0 = /imu/data` | yaw, vyaw |
| `odom1 = /icp_odom` | vx, vy, vyaw — **aucun producteur** (odométrie ICP retirée, voir [État du code](Etat-du-code)) |

Filtre 2D à 30 Hz, `world_frame=odom`, `base_link_frame=base_footprint`, accélérations publiées. Covariances : `/odom` (vx 0,02², vy 0,01², vyaw 10) et IMU (0,1 sur la diagonale).

## Vérifier

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /odometry/filtered --once
```

Sans RTAB-Map, l’absence de `map → odom` est normale. Si la carte tourne avec le robot, vérifier dans l’ordre : signes des roues, yaw de `/odom`, yaw de l’IMU (montée à l’envers, `roll: 3.14159`), puis la pose du lidar.

Sources : `minos_localization/config/ekf.yaml`, `minos_hardware/motor_to_odom.py`, `minos_description/config/sensors_pose.yaml`.
