# Package — minos_demos

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Démonstration aller-retour entre deux points avec Nav2, coordonnée avec un bras Universal Robots. Mode d’emploi : [Démo aller-retour](Exploration-et-demo).

## Exécutables

| Commande | Nœud | Rôle |
|---|---|---|
| `ros2 run minos_demos megageniale_demo` | `aller_retour` | Boucle A/B avec Nav2 et programmes UR DROP/PICK |
| `ros2 run minos_demos set_point a\|b` | `set_point` | Enregistre la pose actuelle comme `point_a` ou `point_b` |
| `ros2 run minos_demos ur_publisher` | `ur_done_publisher` | Republie le front du registre DONE (64) sur `/minos/bras_ur_done` |

## Launch

| Launch | Arguments | Lance |
|---|---|---|
| `minos_ur.launch.py` | `robot_ip` (défaut `10.71.30.63`) | Client Dashboard UR, `ur_rtde_publisher` (registres 64–66 à 50 Hz), `ur_publisher` |

## Interfaces

| Sens | Nom | Type |
|---|---|---|
| Souscription | `/robot_state` | std_msgs/String |
| Souscription | `/rtde/output_bit_register_64`, `_65`, `_66` | example_interfaces/Bool |
| Action client | `navigate_to_pose` | nav2_msgs/NavigateToPose |
| Clients de service | `/dashboard_client/stop`, `load_program`, `play`, `program_state` | std_srvs/Trigger, ur_dashboard_msgs |
| Publication | `/minos/bras_ur_done` | std_msgs/Bool |

## Dépendances

`nav2_msgs`, `tf2_ros_py`, `ur_dashboard_msgs`, `ur_robot_driver`, `ur_rtde_publisher` (sous-module `src/RTDE_ROS2_Publisher`, voir [Installation](Installation-Minos)).
