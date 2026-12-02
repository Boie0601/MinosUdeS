# Package — minos_teleop

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Lance les nœuds de la manette. Le twist_mux n’est **pas** dans ce package : il est lancé par `minos_bringup` ([Commande et états](Commande-et-etats)). Boutons : [Téléopération](Teleoperation).

## Launchs

| Launch | Lance |
|---|---|
| `joystick.launch.py` | `joy_node` (`joy`) et `teleop_node` (`teleop_twist_joy`, sortie remappée vers `/cmd_vel_joy`); argument `use_sim_time` (`false`) |
| `teleop.launch.py` | `joystick.launch.py` (avec `use_sim_time:=true` forcé, même sur le robot réel) + publication unique de `/manuel_active=true` (transient local) |

Inclus par les bringups avec `teleop:=true`.

## Configuration

| Fichier | Contenu |
|---|---|
| `config/joystick.yaml` | `joy_node` (périphérique 0, zone morte 0,05) et `teleop_node` (axes, échelles, boutons LB/RB) |
| `config/twist_mux.yaml` | Ancienne copie, **non utilisée** (la config active est dans `minos_bringup`) |

## Vérifier

```bash
ros2 launch minos_teleop joystick.launch.py
ros2 topic echo /joy
ros2 topic echo /cmd_vel_joy     # LB enfoncé
```
