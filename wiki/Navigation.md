# Navigation Nav2 et réglages

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Prérequis avant le premier objectif

Carte publiée, robot localisé, TF complètes, scan cohérent et circuit de vitesse vérifié. Le robot doit être en mode **`Autonome`** (panneau RViz, touche O ou bouton A) : sinon les verrous du twist_mux bloquent `/cmd_vel_nav_safe`.

## Démarrer

```bash
# Simulation : Nav2 actif par défaut
ros2 launch minos_bringup sim.launch.py localization:=true

# Robot réel
ros2 launch minos_bringup robot.launch.py localization:=true navigation:=true rviz:=true
```

Nav2 peut aussi être lancé seul après le bringup : `ros2 launch minos_navigation navigation.launch.py`. Ne pas lancer de clavier Minos en simulation pendant la navigation : il publie directement sur `/cmd_vel`.

## Nœuds lancés

`controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`, gérés par `lifecycle_manager_navigation`, plus `camera_obstacle_cloud` (désactivable avec `camera_obstacles:=false`).

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 action list -t
```

Tous doivent être `active`. Sinon, lire le **premier** échec dans les logs.

## Envoyer un objectif

Dans RViz : outil **Nav2 Goal**, cliquer dans une zone libre et orienter la flèche. Par ligne de commande (coordonnées à adapter à la carte) :

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}" --feedback
```

Pour annuler : bouton Cancel du panneau Navigation 2 de RViz, ou passer le robot en `Start`/`Stop` (le mux coupe alors la commande).

## Chaîne des commandes

`controller_server` / `behavior_server` → `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel_nav_safe` → twist_mux → `/cmd_vel`.

## Paramètres importants (`minos_navigation/config/nav2_params.yaml`)

| Élément | Valeur |
|---|---|
| Contrôleur | Regulated Pure Pursuit, 20 Hz |
| Vitesse linéaire désirée | 0,2 m/s (doit rester ≤ `MAX_LINEAR_SPEED_LIMIT` = 0,5 m/s) |
| Lookahead | 0,6 m (fixe) |
| Rotation sur place | 1,0 rad/s si l’écart d’angle > 0,785 rad; pas de marche arrière |
| Tolérances du but | 0,05 m / 0,07 rad |
| Progress checker | 0,5 m en 10 s |
| Planificateur | Navfn (Dijkstra), inconnu autorisé, tolérance 0,5 m |
| Velocity smoother | 20 Hz, ±0,5 m/s, ±1,0 rad/s, accél. 0,5 m/s² et 1,0 rad/s² |
| Costmap locale | 3 × 3 m, 0,05 m, `odom`, couche voxel (scan) + inflation |
| Costmap globale | 0,05 m, `map`, statique + obstacles (scan) + inflation |
| Inflation | Rayon 0,65 m, facteur 5 |
| Collision monitor | Approche, 1,2 s avant collision, scan |
| Limite de vitesse | Topic `/speed_limit`, fourni par `plc_com` ou `sim_state_machine` |

## Empreinte du robot

Le bloc `robot_footprint` du YAML est converti en polygone par `navigation.launch.py` et appliqué aux deux costmaps :

| Clé | Valeur |
|---|---|
| `length` × `width` | 0,6 × 0,4 m (centré sur l’essieu) |
| `front_padding` | 0,1 m (marge à l’avant seulement) |
| `left_padding`, `right_padding` | 0,05 m |
| `padding` | 0,05 m (`footprint_padding` de Nav2, tout autour) |

## Régler un robot qui oscille près du but

Vérifier d’abord l’estimation (yaw de `/odom`, IMU, TF), puis les tolérances et la rotation RPP. Modifier un groupe de paramètres à la fois et noter le résultat.

## Sections non utilisées

Le YAML contient aussi `amcl`, `map_saver`, `smoother_server`, `waypoint_follower`, `route_server` et `docking_server`, mais ces serveurs ne sont **pas** lancés par `navigation.launch.py`.
