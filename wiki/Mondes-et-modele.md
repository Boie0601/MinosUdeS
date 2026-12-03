# Modèle du robot, poses des capteurs et mondes Gazebo

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Le modèle

Fichier unique : `src/minos_description/minos_description/description/minos_urdf/robot.urdf.xacro` (généré avec onshape-to-robot puis adapté aux repères ROS). Il sert à la simulation (`display.launch.py`) et au robot réel (`description.launch.py`).

- `base_footprint` au sol, `base_link` à 0,236874 m (X avant, Y gauche, Z haut).
- `chassis_link` garde le repère Onshape (avant = Y) : il ne contient que la CAO et peut être régénéré sans conversion.
- Rayon de roue et entraxe doivent rester identiques à `minos_hardware/config/constants.py`.
- Le plugin Gazebo DiffDrive lit `/cmd_vel` et publie `/odom` sans TF (l’EKF publie `odom → base_footprint`).

Vérifier le modèle sans Gazebo :

```bash
xacro "$(ros2 pkg prefix --share minos_description)/description/minos_urdf/robot.urdf.xacro" > /tmp/minos.urdf
check_urdf /tmp/minos.urdf
```

## Poses des capteurs

`minos_description/config/sensors_pose.yaml` définit, pour `lidar`, `camera` et `imu` : `enabled`, `parent` (défaut `base_link`), `x y z` (m) et `roll pitch yaw` (rad), en axes ROS. `enabled: false` retire le capteur du modèle (lien, joint et capteur Gazebo).

| Capteur | Pose actuelle (dans `base_link`) |
|---|---|
| Lidar | z = 0,133 m, yaw = −π (tourné de 180°) |
| Caméra (`camera_link`) | x = 0,2997 m, z = 0,074 m |
| IMU | z = 0,01 m, roll = π (montée à l’envers, à vérifier sur le robot) |

Modifier ce fichier, recompiler `minos_description` et relancer. Pour un autre fichier : `xacro robot.urdf.xacro sensor_config:=/chemin/autre.yaml` (argument non exposé par les launchs).

## Mondes fournis

| Fichier | Argument |
|---|---|
| `office.sdf` | `world:=office` (défaut) |
| `my_world.sdf` | `world:=my_world` |
| `box_medium.sdf` | `world:=box_medium` |
| `box_large.sdf` | `world:=box_large` |

Les mondes `box_*` utilisent les murs NIST de `meshes/box`.

## Ajouter un monde

1. Créer `src/minos_description/world/nom.sdf` avec `<world name="nom">` (même nom que le fichier).
2. Placer ses ressources dans `meshes/` (installé automatiquement) et les référencer en `package://minos_description/meshes/...`.
3. Recompiler `minos_description`, sourcer, puis `ros2 launch minos_bringup sim.launch.py world:=nom`.

La base RTAB-Map par défaut suit le monde (`minos_sim_nom.db`).

## Rendu en difficulté

Si les capteurs GPU ou la fenêtre Gazebo échouent, essayer ponctuellement le rendu logiciel (beaucoup plus lent) :

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch minos_bringup sim.launch.py main_rviz:=false
```
