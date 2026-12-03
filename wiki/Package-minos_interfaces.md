# Package — minos_interfaces

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Définit les deux messages personnalisés du projet.

```bash
ros2 interface show minos_interfaces/msg/MotorState
ros2 interface show minos_interfaces/msg/StateInfo
```

## `MotorState`

État d'un moteur, publié par `plc_com` sur `/motor_left_state` et `/motor_right_state`.

| Nom | Type | Description |
|---|---|---|
| `stamp` | `builtin_interfaces/Time` | Heure de réception côté ROS |
| `can_id` | `int16` | Identifiant du moteur (0 = moteur perdu) |
| `pos_deg` | `int16` | Position en degrés |
| `pos_rad` | `int16` | Position en radians (tronquée en entier) |
| `cur_a` | `int16` | Courant |
| `spd_erpm` | `int16` | Vitesse électrique (ERPM, signe corrigé) |
| `temp_c` | `int8` | Température (°C) |
| `err` | `uint8` | Code d'erreur du variateur |

## `StateInfo`

Événement de la machine d’états (`/minos/state_info`) ou refus d’une limite de vitesse (`/minos/linear_speed_limit/info`).

| Nom | Type | Description |
|---|---|---|
| `stamp` | `builtin_interfaces/Time` | Horodatage |
| `kind` | `uint8` | Type d’événement (tableau ci-dessous) |
| `state` | `string` | État au moment de l’événement |
| `requested` | `string` | État demandé, ou `speed_limit:<valeur>` pour une limite |
| `reason` | `string` | Description lisible |

### Valeurs de `kind`

| Nom | Valeur | Description |
|---|---|---|
| `KIND_EMERGENCY` | 0 | Arrêt d'urgence |
| `KIND_REFUSED` | 1 | Demande refusée |
| `KIND_PENDING` | 2 | Demande en attente du PLC `Start` |
| `KIND_CANCELLED` | 3 | Demande en attente annulée (Stop, urgence, délai, annulation) |

Une modification d’un `.msg` demande de recompiler tous les packages dépendants (`minos_hardware`, `minos_rviz_panel`) sur toutes les machines.
