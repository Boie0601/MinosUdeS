# Package — minos_localization

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Lance l’EKF `robot_localization` (`ekf_filter_node`) qui fusionne l’odométrie des roues et l’IMU. Toujours lancé par les deux bringups.

```bash
ros2 launch minos_localization localization.launch.py use_sim_time:=false
```

## Entrées, sorties et sélection (`config/ekf.yaml`)

| Élément | Valeur |
|---|---|
| Fréquence / mode | 30 Hz, 2D (`two_d_mode: true`) |
| Repères | `world_frame: odom`, `base_link_frame: base_footprint` |
| `odom0: /odom` | vx, vy |
| `imu0: /imu/data` | yaw, vyaw (gravité retirée) |
| `odom1: /icp_odom` | vx, vy, vyaw — aucun producteur depuis le retrait de l’ICP ([État du code](Etat-du-code)) |
| Sorties | `/odometry/filtered`, `/accel/filtered`, TF `odom → base_footprint` |

Détails et covariances : [TF et odométrie](TF-et-odometrie).

## Vérifier

```bash
ros2 node info /ekf_filter_node
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_footprint
```
