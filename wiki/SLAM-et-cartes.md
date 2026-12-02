# SLAM RTAB-Map, sauvegarde et nouvelles cartes

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Ce qui entre dans RTAB-Map

| Parcours | Images | Scan | Odométrie |
|---|---|---|---|
| Simulation | `/depth_camera/*` | `/scan` | `/odometry/filtered` (EKF) |
| Réel | `/camera/camera/*` (profondeur alignée) | `/scan` | `/odometry/filtered` (EKF) |

Le recalage utilise la caméra pour proposer une fermeture de boucle, puis le scan (ICP) pour la vérifier (`Reg/Strategy: 2`, `Reg/Force3DoF: true`). Les AprilTags ajoutent des repères au graphe ([Caméra et AprilTags](Camera-et-ICP)). Les réglages sont dans `minos_rtabmap/config/rtabmap.yaml`.

## Bases de données

| Parcours | Base par défaut |
|---|---|
| Robot réel | `~/Minos/src/minos_navigation/maps/minos_real.db` |
| Simulation | `~/Minos/src/minos_navigation/maps/minos_sim_<world>.db` |

Le dossier est créé au lancement. `localization:=false` (défaut) **ajoute** à la base existante; pour repartir de zéro, choisir un nouveau `database_path` (ou supprimer/renommer l’ancienne base).

## Créer une carte

```bash
# Simulation
ros2 launch minos_bringup sim.launch.py world:=office navigation:=false

# Robot réel
ros2 launch minos_bringup robot.launch.py rviz:=true \
  database_path:="$HOME/Minos/src/minos_navigation/maps/labo_01.db"
```

Déplacer le robot lentement ([Téléopération](Teleoperation)) et repasser dans des zones déjà vues pour obtenir des fermetures de boucle. Options utiles :

| Option | Effet |
|---|---|
| `rtabmap_viz:=true` | Interface RTAB-Map (graphe, fermetures de boucle, tags) |
| `grid_from_depth:=true` | Carte 2D lidar + profondeur caméra (tables, étagères) |
| `rtabmap_log_level:=info` | Une ligne de statistiques par mise à jour (réel; `warn` par défaut) |

## Vérifier que le SLAM fonctionne

```bash
ros2 node info /rtabmap
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map odom
ros2 param get /rtabmap Mem/IncrementalMemory    # true en cartographie
ros2 param get /rtabmap database_path
```

## Conserver la base

Arrêter RTAB-Map proprement (`Ctrl+C`), puis copier la base :

```bash
cp -a ~/Minos/src/minos_navigation/maps/minos_real.db \
      ~/Minos/src/minos_navigation/maps/minos_real_sauvegarde.db
```

La base `.db` contient tout le graphe SLAM (images, scans, tags), pas seulement la carte 2D.

## Exporter une carte 2D

```bash
ros2 run nav2_map_server map_saver_cli -f ~/Minos/maps_export/labo_01 --ros-args -r map:=/map
```

Produit une image et un YAML. Le bringup ne les utilise pas : la localisation recharge la `.db` avec RTAB-Map.

## Services RTAB-Map

```bash
ros2 service list -t | grep rtabmap
ros2 service call /rtabmap/trigger_new_map std_srvs/srv/Empty '{}'
ros2 service call /rtabmap/pause std_srvs/srv/Empty '{}'
ros2 service call /rtabmap/resume std_srvs/srv/Empty '{}'
```

Confirmer les noms avec `ros2 service list` avant l’appel. Sauvegarder la base avant un `reset`.
