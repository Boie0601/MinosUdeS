# Package — minos_rviz_panel

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle et chargement

Plugin RViz (Qt, C++) `minos_rviz_panel/Minos interface` : affiche l’état du robot, permet de changer de mode et de régler la limite de vitesse. Il est déjà inclus dans `minos_bringup/rviz/minos.rviz`; sinon **Panels → Add New Panel**. Utilisation : [Visualisation](Visualisation).

## Contrat ROS

| Sens | Topic | Type |
|---|---|---|
| Souscription | `/robot_state` | std_msgs/String |
| Souscription | `/minos/state_info` (reliable, transient local) | minos_interfaces/StateInfo |
| Souscription | `/minos/linear_speed_limit` | std_msgs/Float64 |
| Souscription | `/minos/linear_speed_limit/info` | minos_interfaces/StateInfo |
| Publication | `/minos/state_request` | std_msgs/String : `Start`, `Autonome`, `Manuel`, `Stop`, `Arret_Urgence` |
| Publication | `/minos/linear_speed_limit/request` | std_msgs/Float64 |

Couleurs : Start bleu, Autonome vert, Manuel violet, Stop orange, urgence rouge.

## Délais

| Délai | Valeur |
|---|---|
| État périmé (aucun `/robot_state`) | 3 s |
| Demande sans confirmation | 3 s |
| Affichage d’un refus | 8 s |

## Fichiers

`src/minos_panel.cpp`, `include/minos_rviz_panel/minos_panel.hpp`, `plugins.xml`. Dépendances : `rclcpp`, `rviz_common`, `pluginlib`, `std_msgs`, `minos_interfaces`, Qt 5.

Si le panneau n’apparaît pas : recompiler le package et sourcer `~/Minos/install/setup.bash` dans le terminal qui lance RViz.
