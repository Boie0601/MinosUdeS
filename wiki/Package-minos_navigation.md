# Package — minos_navigation

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Configuration et lancement de Nav2. Le dossier `maps/` (créé au lancement) contient aussi les bases RTAB-Map et les points de la démo. Guide : [Navigation](Navigation).

## Launch `navigation.launch.py`

| Argument | Défaut | Effet |
|---|---|---|
| `use_sim_time` | `false` | Horloge de simulation |
| `params_file` | `config/nav2_params.yaml` | Paramètres Nav2 |
| `autostart` | `true` | Activation automatique des nœuds |
| `use_composition` | `False` | Nœuds composables (container non créé par ce launch) |
| `use_respawn` | `False` | Relancer un nœud qui plante |
| `log_level` | `info` | Niveau de log |
| `camera_obstacles` | `true` | Nuage `/camera/obstacle_cloud` à partir de la profondeur |
| `depth_topic`, `depth_camera_info_topic` | RealSense alignée | Source de ce nuage (remplacée en simulation) |
| `namespace` | `''` | Namespace |

Nœuds lancés : `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`, `lifecycle_manager_navigation`, `camera_obstacle_cloud`.

Le bloc `robot_footprint` de `nav2_params.yaml` n’est pas un nœud : le launch le convertit en polygone d’empreinte pour les deux costmaps.

## Fichiers restants à nettoyer

`launch/minos_ur.launch.py` et `minos_navigation/megageniale_demo.py`, `set_point.py`, `ur_publisher.py` sont d’anciennes copies : ils ne sont pas installés comme exécutables. Utiliser [minos_demos](Package-minos_demos).

## Vérifier

```bash
ros2 launch minos_navigation navigation.launch.py --show-args
ros2 lifecycle get /bt_navigator
```
