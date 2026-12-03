# RViz, nuages de points et panneau Minos

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Lancer RViz

RViz est lancé par les bringups (`main_rviz:=true` en simulation, défaut; `rviz:=true` en réel). Seul :

```bash
# Robot réel (ou poste distant)
ros2 launch minos_bringup rviz.launch.py

# Simulation
ros2 launch minos_bringup rviz.launch.py use_sim_time:=true \
  rgb_topic:=/depth_camera/image_raw \
  depth_topic:=/depth_camera/depth_image \
  camera_info_topic:=/depth_camera/camera_info
```

Configuration : `minos_bringup/rviz/minos.rviz` (panneaux Navigation 2 et Minos inclus). **Fermer RViz arrête tout le launch qui l’a lancé**, donc tout le robot si RViz vient de `robot.launch.py`.

## Displays utiles

| Display | Réglage |
|---|---|
| Fixed Frame | `map` avec RTAB-Map, sinon `odom` |
| RobotModel | `/robot_description` |
| LaserScan | `/scan` |
| Map | `/map` et costmaps Nav2 |
| PointCloud2 | `/voxel_cloud` (nuage coloré des images courantes) |
| Path | Chemins Nav2 |

`/voxel_cloud` est produit par le nœud `voxel_cloud` (`rtabmap_util/point_cloud_xyzrgb`, décimation 4) du launch RViz (`voxel_cloud:=false` pour le couper). Ce n’est pas la carte 3D accumulée.

## Panneau Minos

Déjà présent dans `minos.rviz`. Sinon : **Panels → Add New Panel → `minos_rviz_panel/Minos interface`**.

- Affiche l’état (`/robot_state`) et les événements (`/minos/state_info` : urgence, refus, demande en attente).
- Boutons Start, Autonome, Manuel, Stop et ARRÊT D’URGENCE → `/minos/state_request`.
- Champ de limite de vitesse + « Appliquer » → `/minos/linear_speed_limit/request`; affiche la limite confirmée.
- État considéré périmé après 3 s sans message; un refus reste affiché 8 s.

Le panneau fonctionne en réel (`state_machine`) comme en simulation (`sim_state_machine`).

## Modèle absent

Vérifier `/robot_description`, le Fixed Frame et que le terminal a sourcé `~/Minos/install/setup.bash` (meshes et plugin du panneau). Ne pas lancer `joint_state_publisher` en parallèle des vrais `/joint_states`.
