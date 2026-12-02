# Package — sllidar_ros2

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Pilote constructeur SLAMTEC (version 1.0.1, SDK C++ inclus). Construit `sllidar_node` et `sllidar_client` (exemple). Minos utilise un **RPLIDAR A2M12** via `sllidar_a2m12_launch.py`.

```bash
ros2 launch sllidar_ros2 sllidar_a2m12_launch.py serial_port:=/dev/ttyUSB0
```

Ne pas lancer en même temps que le bringup (`lidar:=false` pour le tester seul).

## Interfaces

| Interface | Type | Usage |
|---|---|---|
| `/scan` | sensor_msgs/LaserScan | Mesures 2D |
| `/start_motor`, `/stop_motor` | std_srvs/srv/Empty | Démarrer / arrêter le moteur du lidar |

## Paramètres du launch A2M12

| Argument | Défaut |
|---|---|
| `channel_type` | `serial` |
| `serial_port` | `/dev/ttyUSB0` |
| `serial_baudrate` | `256000` |
| `frame_id` | `lidar_link` |
| `inverted` | `false` |
| `angle_compensate` | `true` |
| `scan_mode` | `Sensitivity` (déclaré, mais pas transmis au nœud) |

## Autres launchs

Le package contient les launchs constructeur des autres modèles (A1, A2M7, A2M8, A3, C1, S1, S1 TCP, S2, S2E, S3, T1) et leurs variantes `view_*` qui ouvrent RViz. Ils ne sont pas utilisés par Minos.

Règles udev du constructeur : `scripts/create_udev_rules.sh` (crée `/dev/rplidar`).
