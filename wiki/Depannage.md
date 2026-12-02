# Dépannage par symptôme

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Installation et compilation

| Symptôme | Cause probable | Action |
|---|---|---|
| `ros2: command not found` | ROS non sourcé | `source /opt/ros/jazzy/setup.bash` |
| Package Minos introuvable | Workspace non sourcé | `source ~/Minos/install/setup.bash` |
| `tm_imu` inconnu alors que le dossier `imu` existe | Nom du package ≠ nom du dossier | Utiliser `tm_imu` |
| rosdep bloque sur `ur_rtde_publisher` ou `libqt5-widgets` | Sous-module vide / clé Qt | `--skip-keys` ([Installation](Installation-Minos)) |
| Cartes créées au mauvais endroit | Workspace ailleurs que `~/Minos` | Cloner dans `~/Minos` ou passer `database_path` |

## Simulation

**Le robot ne bouge pas avec Nav2 ou la manette.** La machine simulée démarre en `Start` : choisir `Autonome` ou `Manuel` dans le panneau RViz. Puis vérifier `/cmd_vel_nav_safe` → `/cmd_vel`.

**Le robot bouge au clavier mais Nav2 est « bloqué ».** En simulation, le clavier publie directement `/cmd_vel` : l’arrêter pendant la navigation.

**Les odométries ne progressent pas.** Gazebo en pause, `/clock` absent ou `use_sim_time` incorrect.

**Pas d’images ou pas de scan.** Rendu GPU de Gazebo; essayer `LIBGL_ALWAYS_SOFTWARE=1` pour diagnostiquer ([Modèle et mondes](Mondes-et-modele)).

## PLC et robot réel

**`Cannot assign requested address`.** `192.168.0.2` n’est pas configurée sur l’IPC (`ip -br addr`).

**`Address already in use`.** Une autre instance de `plc_com` tourne (`ss -ltnp`).

**`/cmd_vel` reçoit des commandes mais le robot ne bouge pas.** Vérifier `/robot_state` (Manuel/Autonome), `/plc_state` (`Start`), puis `/cmd_vel_state_mach`.

**Demande de mode « en attente ».** Le PLC n’est pas en `Start` (souvent `Idle`); la demande expire après 10 s.

**Passage inattendu en urgence.** Lire la cause dans le panneau ou `/minos/state_info` : moteur `can_id=0`, image ou scan invalide, caméra muette 15 s, lidar muet 5 s, ou urgence du PLC.

**« Motor feedback timeout, assuming zero velocity ».** Plus de retour moteur du PLC depuis 0,2 s (Stop, urgence ou connexion perdue).

**La limite de vitesse ne change pas.** Le clavier/panneau attend la confirmation de `plc_com` sur `/minos/linear_speed_limit`; une augmentation est refusée pendant une urgence.

## Estimation et TF

**`Invalid frame ID '/odom'`.** Un nom de topic utilisé comme frame : le frame est `odom`.

**La carte tourne quand le robot pivote.** Vérifier dans l’ordre : signes des roues, yaw de `/odom`, yaw de l’IMU (montage à l’envers), pose du lidar. Une seule source doit publier chaque TF.

**`/icp_odom` dans la config EKF.** Entrée `odom1` sans producteur depuis le retrait de l’ICP : sans effet, à retirer ([État du code](Etat-du-code)).

**IMU silencieuse.** Le pilote refuse un quaternion invalide (avertissement dans les logs); vérifier la configuration du capteur ([Configuration de l'IMU](Configuration-IMU)).

## RTAB-Map

**Carte absente alors que les capteurs fonctionnent.** Vérifier les abonnements (`ros2 node info /rtabmap`), la synchronisation des images et `/odometry/filtered`. Avec `camera:=false`, RTAB-Map attend des images qui n’arrivent pas.

**Pas de statistiques dans le terminal.** Normal en réel (`warn`) : `rtabmap_log_level:=info`.

**Ancienne carte rechargée.** `localization:=false` complète la base existante; choisir un autre `database_path`.

**Localisation par tags impossible.** La carte ne contient pas de tag, tag 0 utilisé, ou taille différente de `Marker/Length`.

## Navigation et panneau

**Le but est accepté mais le robot ne bouge pas.** Mode `Autonome` ? Puis contrôleur → smoother → collision monitor → mux → machine d’états → PLC, une étape à la fois.

**Un nœud Nav2 reste `unconfigured`.** Lire le premier échec du `lifecycle_manager_navigation`.

**Oscillations près du but.** Valider l’estimation, puis tolérances (0,05 m / 0,07 rad) et rotation RPP.

**Panneau « En attente… ».** Aucune machine d’états lancée (`hardware:=false` en réel, ou `state_machine:=false` en simulation).

**Tout s’arrête quand on ferme RViz.** Comportement voulu de `rviz.launch.py` : lancer RViz séparément pour pouvoir le fermer.
