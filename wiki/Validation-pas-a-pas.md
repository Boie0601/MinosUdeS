# Validation progressive de Minos

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Valider chaque étape avant d’ajouter la suivante. Noter la date, l’ordinateur, le commit et le profil utilisé.

## 1. Installation

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/Minos/install/setup.bash"
ros2 pkg executables minos_hardware
ros2 interface show minos_interfaces/msg/MotorState
ros2 launch minos_bringup sim.launch.py --show-args
```

## 2. Infrastructure sans SLAM ni navigation

- Simulation : `sim.launch.py navigation:=false rtabmap:=false main_rviz:=false`
- Réel : `robot.launch.py rtabmap:=false`

Attendu : modèle, capteurs, EKF, twist_mux, machine d’états et `/odom`. Pas de `/map` ni de `map → odom`.

## 3. Mesures et repères

| Vérification | Attendu | Si échec |
|---|---|---|
| `/odom` et retours moteurs | Messages récents, signes cohérents | TCP/PLC, conversions |
| `/imu/data` | Quaternion valide, ~9,81 m/s² en z au repos | Configuration IMU, montage |
| `/scan` | Frame `lidar_link`, murs cohérents dans RViz | Port série, pose du lidar |
| Images RGB / profondeur | Même résolution, horodatages proches | USB 3, profil |
| `odom → base_footprint` | Publiée par l’EKF seulement | Autre publisher de TF |

Vérifier une avance puis une rotation antihoraire (vitesses positives).

## 4. Modes et contrôle manuel (réel)

Observer `/robot_state`, `/plc_state`, `/minos/state_info`. Tester : refus d’un mode en Stop, urgence (panneau, U, bouton Logo), fin d’urgence, puis déplacement lent au clavier en `Manuel`.

## 5. Cartographie puis localisation

Cartographier (`rtabmap:=true`, défaut), observer `/map`, fermer proprement, sauvegarder la `.db`, puis relancer avec `localization:=true`. Attendu : `Mem/IncrementalMemory=false` et scan superposé à la carte. [SLAM](SLAM-et-cartes), [Localisation](Localisation).

## 6. Chaîne de commande Nav2

```bash
ros2 topic info /cmd_vel_nav --verbose
ros2 topic info /cmd_vel_smoothed --verbose
ros2 topic info /cmd_vel_nav_safe --verbose
ros2 lifecycle get /bt_navigator
```

Mode `Autonome`, puis un objectif court dans une zone libre. Vérifier la pose finale, l’annulation, et l’effet d’une limite de vitesse.

## 7. Démo

Définir A et B (`set_point`), lancer le pilote UR et la démo, passer en `Autonome`. Tester une sortie du mode pendant un trajet (le but doit être annulé). [Démo](Exploration-et-demo).

Conserver un rosbag et les paramètres effectifs : [Diagnostic](Diagnostic-et-enregistrement).
