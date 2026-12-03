# Robot réel — démarrage et validation

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Conditions de départ

Avoir terminé [l’installation](Installation-Minos), [la préparation réseau/matériel](Reseau-et-materiel) et [la mise sous tension](Démarrer-le-robot). Pour les premiers essais, garder les roues hors du sol et savoir où est l'arrêt d'urgence matériel.

## 1. Démarrer les capteurs, le PLC et l’EKF

```bash
cd "$HOME/Minos"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch minos_bringup robot.launch.py rtabmap:=false
```

Par défaut, `robot.launch.py` lance : modèle et TF fixes, lidar, caméra, IMU, `hardware` (plc_com, machine d’états, odométrie roues), EKF, twist_mux et **RTAB-Map** (`rtabmap:=true`). Nav2, manette et RViz sont désactivés. Toutes les options : [minos_bringup](Package-minos_bringup).

Pour tester les capteurs sans ouvrir les sockets PLC : `hardware:=false`.

## 2. Examiner les données

```bash
ros2 topic hz /scan
ros2 topic hz /imu/data
ros2 topic hz /camera/camera/color/image_raw
ros2 topic echo /plc_state --once --qos-durability transient_local
ros2 topic echo /motor_left_state --once
ros2 topic hz /odom
ros2 topic hz /odometry/filtered
```

Si le PLC n'envoie plus de retour moteur pendant 0,2 s, `plc_com` et `motor_to_odom` publient une vitesse nulle (avertissement « Motor feedback timeout »).

## 3. Valider les repères et les signes

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_footprint lidar_link
ros2 run tf2_ros tf2_echo base_footprint imu_link
```

Vérifier qu'une avance donne `linear.x` positif et qu'une rotation antihoraire donne `angular.z` positif dans `/odom`. Les poses des capteurs viennent de `minos_description/config/sensors_pose.yaml` ([Modèle](Mondes-et-modele)).

## 4. Tester le contrôle manuel

Dans un autre terminal :

```bash
ros2 run minos_hardware key_controller
```

Au démarrage, le clavier publie `/manuel_active=true` : la machine d’états passe de `Start` à `Manuel` si le PLC est en `Start`. Vérifier l’état **accepté** :

```bash
ros2 topic echo /robot_state
ros2 topic echo /minos/state_info --qos-durability transient_local
```

Les commandes ne passent au PLC qu'en `Manuel` ou `Autonome` **et** si `/plc_state` vaut `Start`. Touches et limites : [Téléopération](Teleoperation). Règles des modes : [Commande et états](Commande-et-etats).

## 5. Visualiser

Ajouter `rviz:=true` au bringup, ou depuis un autre ordinateur ([Réseau](Reseau-et-materiel)) :

```bash
ros2 launch minos_bringup rviz.launch.py
```

Fixed Frame `map` avec RTAB-Map, sinon `odom`. Le panneau Minos permet de changer de mode et de limiter la vitesse ([Visualisation](Visualisation)).

## 6. Cartographier, se localiser puis naviguer

Arrêter le bringup puis le relancer avec les bonnes options; ne pas lancer deux `robot.launch.py` en même temps.

```bash
# Cartographie (RTAB-Map activé par défaut)
ros2 launch minos_bringup robot.launch.py rviz:=true

# Localisation dans la carte enregistrée + Nav2
ros2 launch minos_bringup robot.launch.py localization:=true navigation:=true rviz:=true
```

Le script `src/minos_bringup/launch_robot_nav.sh` ouvre deux terminaux : le bringup en localisation AprilTags seulement, puis Nav2 après 5 s.

Détails : [SLAM](SLAM-et-cartes), [Localisation](Localisation), [Navigation](Navigation).
