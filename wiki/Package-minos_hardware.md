# Package — minos_hardware

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Communication avec le PLC, machine d’états, odométrie des roues et clavier. `hardware.launch.py` (inclus par `robot.launch.py` si `hardware:=true`) lance `plc_com`, `state_machine` et `motor_to_odom`. Ne pas le lancer une deuxième fois : il ouvre les ports TCP.

## Nœuds

| Exécutable | Rôle | Entrées | Sorties |
|---|---|---|---|
| `plc_com` | Serveur TCP vers le PLC ([Protocole](Protocole-PLC)) | `/cmd_vel_state_mach`, `/robot_state`, `/minos/linear_speed_limit/approved`, TCP 2005 | TCP 2000, `/motor_*_state`, `/plc_state`, `/minos/linear_speed_limit`, `/speed_limit` |
| `state_machine` | Machine d’états du robot réel ([Commande et états](Commande-et-etats)) | `/cmd_vel`, `/plc_state`, `/motor_*_state`, caméra, `/scan`, `/joy`, `/key_state`, `/minos/state_request`, `/manuel_active`, demandes de limite | `/robot_state`, `/cmd_vel_state_mach`, verrous du mux, `/minos/state_info`, limite approuvée |
| `motor_to_odom` | Odométrie des roues, 100 Hz | `/motor_left_state`, `/motor_right_state` | `/odom`, `/joint_states` |
| `sim_state_machine` | Machine d’états de simulation, sans PLC (lancée par `sim.launch.py`) | `/minos/state_request`, demandes de limite | `/robot_state`, `/block_stop`, `/block_autonome`, `/minos/state_info`, `/speed_limit` |
| `key_controller` | Clavier, dans un terminal ([Téléopération](Teleoperation)) | Clavier, `/robot_state`, présence de `/clock` | `/cmd_vel_teleop` ou `/cmd_vel`, `/key_state`, `/manuel_active`, demandes de limite |

```bash
ros2 run minos_hardware key_controller
```

## Constantes (`minos_hardware/config/constants.py`)

| Constante | Valeur |
|---|---|
| `DISTANCE_ENTRE_ROUES` | 0,334 m |
| `RAYON_ROUE` | 0,04931 m |
| `GEAR_RATIO` / `POLE_PAIRS` | 6 / 14 |
| `LEFT_MOTOR_DIRECTION` / `RIGHT_MOTOR_DIRECTION` | −1 / +1 |
| `MIN_LINEAR_SPEED_LIMIT` / `MAX_LINEAR_SPEED_LIMIT` | 0,05 / 0,5 m/s |

Dans `plc_com.py` : adresse `192.168.0.2`, ports 2005/2000, `ACC_MAX` 1,5 m/s², `CMD_TIMEOUT` 0,5 s, `MOTOR_STATE_TIMEOUT` 0,2 s. `motor_to_odom` déclare seulement `odom_frame` (`odom`) et `base_frame` (`base_footprint`).

## Vérifier

```bash
ros2 pkg executables minos_hardware
ros2 topic echo /plc_state --once --qos-durability transient_local
ros2 topic echo /robot_state
```
