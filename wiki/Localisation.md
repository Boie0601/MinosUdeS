# Se localiser dans une carte enregistrée

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Deux estimations complémentaires

L’EKF (`minos_localization`) estime le mouvement dans `odom`, en cartographie comme en localisation. RTAB-Map situe ce repère dans `map` à partir de la base enregistrée.

`localization:=true` règle RTAB-Map en `Mem/IncrementalMemory=false` et `Mem/InitWMWithAllNodes=true` : la carte est chargée et n’est pas modifiée. La base doit déjà contenir une carte ([SLAM](SLAM-et-cartes)).

## Lancer

```bash
# Simulation (base minos_sim_<world>.db)
ros2 launch minos_bringup sim.launch.py localization:=true

# Robot réel (base minos_real.db)
ros2 launch minos_bringup robot.launch.py localization:=true rviz:=true

# Autre base
ros2 launch minos_bringup robot.launch.py localization:=true \
  database_path:="$HOME/Minos/src/minos_navigation/maps/labo_01.db"
```

Attendre que le robot soit localisé (scan superposé aux murs) avant d’activer la navigation.

## Localisation par AprilTags seulement

```bash
ros2 launch minos_bringup robot.launch.py localization:=true localization_tags_only:=true navigation:=true
```

Relocalisation uniquement par les tags : pas de comparaison d’images ni de proximité lidar; l’orientation du tag corrige aussi le cap. La carte doit contenir des tags. Le script `src/minos_bringup/launch_robot_nav.sh` lance ce mode puis Nav2 dans deux terminaux.

## Fournir une pose initiale

Format `"x y z roll pitch yaw"` dans le repère `map` (mètres, radians). Vide par défaut : RTAB-Map attend de reconnaître un lieu.

```bash
ros2 launch minos_bringup sim.launch.py localization:=true initial_pose:='1.0 -0.5 0.0 0.0 0.0 0.0'
```

## Vérifications

```bash
ros2 param get /rtabmap Mem/IncrementalMemory    # false
ros2 param get /rtabmap database_path
ros2 run tf2_ros tf2_echo map base_footprint
```

Dans RViz (`Fixed Frame = map`), les murs du scan doivent rester superposés à la carte quand le robot bouge. Des petites corrections de `map → odom` sont normales; des sauts répétés ne le sont pas.

## AMCL

Le fichier `nav2_params.yaml` contient une section `amcl`, mais AMCL n’est pas lancé : la localisation se fait uniquement avec RTAB-Map.
