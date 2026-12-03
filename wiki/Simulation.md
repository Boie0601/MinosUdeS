# Simulation Gazebo — procédure pas à pas

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## 1. Préparer le terminal

```bash
cd "$HOME/Minos"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Fermer les anciennes simulations pour éviter plusieurs `/clock` ou modèles.

## 2. Lancer la simulation complète

```bash
ros2 launch minos_bringup sim.launch.py
```

Par défaut : Gazebo (monde `office`), modèle `minos`, pont ROS–Gazebo, EKF, twist_mux, machine d’états simulée (`sim_state_machine`), RTAB-Map en cartographie, Nav2 et RViz. Toutes les options : [minos_bringup](Package-minos_bringup).

Pour l'infrastructure seule :

```bash
ros2 launch minos_bringup sim.launch.py navigation:=false rtabmap:=false main_rviz:=false
```

Le robot apparaît à `x=1.0`, `y=-0.5`, `z=0.65` (codé dans `minos_description/launch/display.launch.py`). Vérifier que la simulation n’est pas en pause.

## 3. Vérifier les capteurs et TF

```bash
ros2 topic echo /clock --once
ros2 topic hz /scan                     # 10 Hz
ros2 topic hz /imu/data                 # 100 Hz
ros2 topic hz /depth_camera/image_raw   # 5 Hz
ros2 topic hz /odometry/filtered        # 30 Hz
ros2 run tf2_ros tf2_echo odom base_footprint
```

## 4. Choisir le mode du robot

La machine d’états simulée démarre en `Start` : **le robot ne bouge pas** tant que le mode `Autonome` (Nav2) ou `Manuel` (manette) n’est pas choisi dans le panneau Minos de RViz. Par ligne de commande :

```bash
ros2 topic pub --once /minos/state_request std_msgs/msg/String "{data: Autonome}"
```

## 5. Déplacer le modèle au clavier

```bash
ros2 run minos_hardware key_controller
```

En simulation (présence de `/clock`), le clavier publie **directement sur `/cmd_vel`**, sans passer par le twist_mux ni la machine d’états. L’arrêter avant un essai Nav2. Touches : [Téléopération](Teleoperation).

## 6. SLAM, localisation et navigation

La base de carte par défaut est `~/Minos/src/minos_navigation/maps/minos_sim_<world>.db` (une par monde).

```bash
# Cartographier avec l'interface RTAB-Map
ros2 launch minos_bringup sim.launch.py rtabmap_viz:=true

# Se localiser dans la carte déjà faite
ros2 launch minos_bringup sim.launch.py localization:=true
```

Envoyer un objectif avec l’outil **Nav2 Goal** de RViz après avoir choisi `Autonome`. Voir [SLAM](SLAM-et-cartes), [Localisation](Localisation), [Navigation](Navigation).

## 7. Changer de monde

`world:=office` (défaut), `my_world`, `box_medium` ou `box_large` (nom du fichier dans `minos_description/world/`, sans `.sdf`). [Ajouter un monde](Mondes-et-modele).

## Arrêter

Arrêter le clavier, puis les launchs avec `Ctrl+C`. Laisser RTAB-Map fermer sa base avant de la copier.
