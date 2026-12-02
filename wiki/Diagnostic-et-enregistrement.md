# Diagnostic, logs et enregistrement rosbag

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Lire le graphe avant de changer la configuration

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /cmd_vel --verbose      # publishers, subscribers, QoS
ros2 node info /ekf_filter_node
ros2 run tf2_tools view_frames
```

Un topic listé peut n’avoir aucun publisher. Une souscription `reliable` ne reçoit pas un publisher `best effort`.

## Diagnostic par couche

| Couche | Observation | Conclusion |
|---|---|---|
| Réseau | Ping répond | IP accessible, pas encore le service |
| TCP PLC | Deux connexions établies (ports 2000 et 2005) | Liaison présente |
| Retours moteurs | `/motor_*_state` récents, `can_id` ≠ 0 | Données reçues |
| EKF | `/odometry/filtered` à 30 Hz | Filtre actif |
| TF | `map → base_footprint` disponible | Chaîne de repères complète |
| Nav2 | Nœuds `active`, but accepté | Serveurs prêts |
| Commande | Message à chaque étape jusqu’à `/cmd_vel_state_mach` | Localise un blocage |

## Enregistrer un problème

```bash
mkdir -p ~/Minos/diagnostics
ros2 bag record -o ~/Minos/diagnostics/essai_01 \
  /tf /tf_static /odom /odometry/filtered /imu/data /scan \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_nav_safe /cmd_vel /cmd_vel_state_mach \
  /robot_state /plc_state /motor_left_state /motor_right_state \
  /minos/state_info /minos/linear_speed_limit
```

Ajouter les images et CameraInfo pour un problème RTAB-Map (beaucoup plus lourd).

```bash
ros2 param dump /ekf_filter_node > ~/Minos/diagnostics/ekf.yaml
ros2 param dump /rtabmap > ~/Minos/diagnostics/rtabmap.yaml
ros2 param dump /controller_server > ~/Minos/diagnostics/controller.yaml
```

## Rejouer sans piloter le robot

Rejouer dans un domaine ROS séparé, sans les topics de commande :

```bash
export ROS_DOMAIN_ID=43
ros2 bag play ~/Minos/diagnostics/essai_01 --clock \
  --topics /tf /tf_static /odom /odometry/filtered /imu/data /scan
```

Les outils d’analyse doivent alors utiliser `use_sim_time:=true`.

## Logs et versions

Logs ROS : `~/.ros/log`; logs de build : `~/Minos/log`. RTAB-Map est en `warn` sur le robot réel (`rtabmap_log_level:=info` pour plus de détails). Joindre la branche et le commit (`git rev-parse HEAD`) et `dpkg-query -W 'ros-jazzy-*'` à un rapport de problème.
