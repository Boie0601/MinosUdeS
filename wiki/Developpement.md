# Développement et maintenance

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Organisation du travail

Une branche par évolution, une pull request relue avant fusion dans `main`, des commits descriptifs. Le wiki doit suivre le code qu’il décrit.

```bash
git status
git branch --show-current
git rev-parse HEAD
```

## Où modifier quoi

| Besoin | Fichier |
|---|---|
| Ajouter/retirer un composant au démarrage | `minos_bringup/launch/robot.launch.py` ou `sim.launch.py` |
| Géométrie du robot | `minos_description/.../robot.urdf.xacro` **et** `minos_hardware/config/constants.py` |
| Poses des capteurs | `minos_description/config/sensors_pose.yaml` |
| Topic ponté ROS/Gazebo | `minos_description/config/bridge_config.yaml` |
| EKF | `minos_localization/config/ekf.yaml` |
| IP/ports PLC, rampe, watchdogs | `minos_hardware/minos_hardware/plc_com.py` |
| Limites de vitesse | `minos_hardware/config/constants.py` (garder `desired_linear_vel` de Nav2 ≤ max) |
| États et transitions | `stateMach.py` (réel) **et** `sim_state_machine.py` (simulation) |
| Messages | `minos_interfaces/msg/*.msg` |
| Priorités/verrous du mux | `minos_bringup/config/twist_mux.yaml` |
| Nav2 et empreinte | `minos_navigation/config/nav2_params.yaml` |
| SLAM, AprilTags | `minos_rtabmap/config/rtabmap.yaml` (topics/modes : `rtabmap.launch.py`) |
| Panneau RViz | `minos_rviz_panel/src/minos_panel.cpp` |
| Disposition RViz | `minos_bringup/rviz/minos.rviz` |
| Démo | `minos_demos/minos_demos/megageniale_demo.py` |

## Ajouter une source de commande (code étudiant)

Publier un `geometry_msgs/Twist` sur `/cmd_vel_student` : le twist_mux le laisse passer en mode `Autonome` (priorité 20, au-dessus de Nav2). Ne jamais publier directement sur `/cmd_vel` ou `/cmd_vel_state_mach`.

## Ajouter un nœud Python

Créer le module dans le dossier Python du package (avec `__init__.py`), déclarer l’entry point dans `setup.py` (ou `setup.cfg` pour `minos_demos`), ajouter les dépendances au `package.xml`, recompiler. Pour un nouveau topic, définir le type, le frame, la fréquence, la QoS et le comportement en l’absence de données.

## Modifier une interface

Recompiler `minos_interfaces` et ses dépendants sur toutes les machines, puis relancer les nœuds :

```bash
colcon build --symlink-install --packages-up-to minos_hardware minos_rviz_panel
```

## Vérifier

Un launch : `--show-args` puis lancement isolé. Une TF : `view_frames` et mouvement réel. Du matériel : unités et signes roues hors du sol avant de combiner les fonctions. Les tests `colcon test` présents sont des gabarits (style, copyright) : ils ne valident pas le robot.

Les cartes `.db` sont dans `src/minos_navigation/maps` et ne sont pas dans `.gitignore` : ne pas les committer par erreur.

## Mettre le wiki à jour

À chaque évolution : fiche du package, guide touché, tableaux de topics/TF et [État du code](Etat-du-code). Voir [Modifier ce wiki](Publication-du-wiki).
