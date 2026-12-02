# État du code et corrections à prévoir

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Incohérences observées dans le code actuel (branche `NEW_DOC_INFO`, décembre 2026). **Aucune correction n’a été appliquée.** Retirer une ligne une fois corrigée.

| ID | Fichier | Constat | Conséquence |
|---|---|---|---|
| C01 | `minos_localization/config/ekf.yaml` | `odom1: /icp_odom` reste configuré alors que l’odométrie ICP a été retirée | Entrée sans effet, trompeuse |
| C02 | `minos_navigation/` | Copies de `megageniale_demo.py`, `set_point.py`, `ur_publisher.py` et `launch/minos_ur.launch.py`, non installées (pas d’entry points) | `minos_navigation/minos_ur.launch.py` échoue (`ur_publisher` introuvable); utiliser `minos_demos` |
| C03 | `minos_navigation/launch/navigation.launch.py` | `camera_obstacles` vaut `true` alors qu’aucune costmap n’utilise `/camera/obstacle_cloud` | Calcul inutile sur l’IPC; mettre `false` ou retirer |
| C04 | `minos_teleop/launch/teleop.launch.py` | Passe `use_sim_time:=true` au joystick, même sur le robot réel; ne déclare pas `use_sim_time` | Horloge incorrecte en réel |
| C05 | `minos_teleop/config/twist_mux.yaml` | Copie non utilisée, avec l’ancien verrou `/emergency_stop` | Confusion; à supprimer |
| C06 | `minos_bringup/launch/robot.launch.py`, `sim.launch.py` | Commentaires : « teleop lance un twist_mux propre » et verrou `/emergency_stop` | Faux : pas de mux dans teleop, verrou `/emergency_stop_lock` |
| C07 | `minos_bringup/ROBOT_LAUNCH_FLAGS.md` | Exemple `rtabmap_args:=--delete_db_on_start` et « teleop publie `/cmd_vel_teleop` » | L’argument n’est pas transmis (sans effet); la manette publie `/cmd_vel_joy` |
| C08 | `robot.launch.py`, `sim.launch.py`, `rtabmap.launch.py`, `megageniale_demo.py` | Dossier des cartes codé en dur : `~/Minos/src/minos_navigation/maps` | Le workspace doit être à `~/Minos` |
| C09 | `src/RTDE_ROS2_Publisher` | Sous-module sans `.gitmodules` | Dossier vide après un clone; `minos_demos/minos_ur.launch.py` échoue (`ur_rtde_publisher` absent) |
| C10 | `minos_hardware/plc_com.py` | Logs de connexion avec ports inversés (« RÉCEPTION (2000) », « ENVOI (2005) ») | Diagnostic trompeur |
| C11 | `minos_hardware/key_controller.py` | Touche X annoncée dans l’aide mais désactivée | Aide trompeuse |
| C12 | `minos_hardware/key_controller.py` | En simulation, publie directement `/cmd_vel` | Contourne le twist_mux et la machine simulée |
| C13 | `sllidar_ros2/launch/sllidar_a2m12_launch.py` | `scan_mode` déclaré mais pas transmis au nœud | Le mode `Sensitivity` n’est pas imposé |
| C14 | `realsense_d415/launch/rs_launch.py` | `global_settings.yaml` cherché via `__file__` | Peut échouer selon l’installation |
| C15 | `minos_description/config/sensors_pose.yaml` | IMU `roll: 3.14159` marqué « à vérifier sur le vrai robot » | Orientation IMU à confirmer |
| C16 | `minos_bringup/package.xml` | Dépend de `slam_toolbox` (non utilisé); ne déclare pas `twist_mux`, `rtabmap_util` | rosdep installe trop ou pas assez |
| C17 | `minos_navigation/config/nav2_params.yaml` | Sections `amcl`, `smoother_server`, `waypoint_follower`, `route_server`, `docking_server`, `map_saver` jamais lancées | Fichier plus long que nécessaire |
| C18 | `minos_description/launch/display.launch.py` | Position de spawn codée en dur (1,0; −0,5; 0,65) | Non réglable depuis `sim.launch.py` |

## Ordre de reprise conseillé

Installation → capteurs seuls → TF et EKF → TCP et unités PLC → machine d’états et verrous → contrôle manuel → SLAM/localisation → Nav2 → démo. [Validation progressive](Validation-pas-a-pas).
