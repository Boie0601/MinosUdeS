# Package — tm_imu

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle, nom et lancement

Le dossier `src/imu` installe le package **`tm_imu`** et l’exécutable C++ `transducer_m_imu`, pour l’IMU TransducerM TM151. C’est le package du fabricant avec quelques modifications (bibliothèques EasyProfile et serialib incluses). Le package original et le logiciel de configuration sont sur le [site du fabricant](https://www.syd-dynamics.com/download-center/). Configuration du capteur : [Configuration de l'IMU](Configuration-IMU).

```bash
ros2 launch tm_imu imu.launch.py
```

Le launch nomme le nœud `/tm_imu`, remappe `/imu_data` → `/imu/data` et `/tf` → `/tf_unused`.

| Paramètre (`src/imu/config/params.yaml`) | Valeur |
|---|---|
| `imu_baudrate` | 115200 |
| `imu_port` | `/dev/ttyACM0` |
| `imu_frame_id` | `imu_link` |
| `parent_frame_id` | `base_link` |
| `timer_period` | 5 ms |
| `transform` | Six zéros (TF non publiée) |

## Traitement des mesures

- Mode Combo : quaternion (w, x, y, z), accélérations converties de g en m/s² (× 9,80665), vitesses angulaires en rad/s.
- Un quaternion non fini ou de norme éloignée de 1 de plus de 0,1 n’est pas publié (avertissement dans les logs).
- Covariances : 0,1 sur la diagonale, 0 ailleurs.

## Topics et TF

| Topic | Type |
|---|---|
| `/imu/data` | sensor_msgs/Imu |
| `/imu_data_rpy` | sensor_msgs/MagneticField (angles en degrés dans les champs x/y/z) |
| `/imu_data_mag` | sensor_msgs/MagneticField |

Le nœud ne publie pas de TF : la pose de `imu_link` vient du modèle (`sensors_pose.yaml`).

## Vérifier

```bash
ros2 topic echo /imu/data --once
ros2 topic hz /imu/data
ros2 run tf2_ros tf2_echo base_footprint imu_link
```
