# Protocole TCP entre ROS et le PLC

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Connexions et cadence

`plc_com.py` ouvre deux serveurs TCP sur l’IPC `192.168.0.2`. Le PLC s’y connecte comme client :

| Port | Sens | Contenu |
|---|---|---|
| 2000 | IPC → PLC | Consignes des roues + code d’état, 20 Hz |
| 2005 | PLC → IPC | Retours moteurs + état du PLC, trames de 21 octets |

Les messages de log de connexion affichent les numéros de ports inversés. Le programme PLC est disponible dans [PLC programme](PLC-programme).

## IPC → PLC : 12 octets

Format **`>iii`** : big endian, trois entiers signés 32 bits. La trame est envoyée même sans commande (vitesses nulles), pour que le PLC reçoive toujours le code d’état.

| Offset | Champ | Traitement |
|---:|---|---|
| 0 | Consigne moteur gauche (ERPM) | Signe −1 |
| 4 | Consigne moteur droit (ERPM) | Signe +1 |
| 8 | Code d’état ROS | Table ci-dessous |

| État ROS | Code |
|---|---:|
| Arret_Urgence (ou inconnu) | 0 |
| Stop | 1 |
| Start | 2 |
| Autonome, Manuel | 3 |

Calcul pour une commande `(v, w)` reçue sur `/cmd_vel_state_mach` :

1. Limite de vitesse : `v` et `w` réduits du même facteur si `|v|` dépasse la limite appliquée.
2. Cinématique : `vG = v − wL/2`, `vD = v + wL/2` (L = 0,334 m).
3. Rampe : 1,5 m/s² max par roue, facteur commun aux deux roues (garde la courbure).
4. Conversion : m/s → rad/s (r = 0,04931 m) → RPM roue → ×6 (réduction) → ×14 (paires de pôles) = ERPM, borné à ±100 000.

Watchdog : sans nouvelle commande depuis 0,5 s, la consigne revient à zéro en suivant la rampe.

## PLC → IPC : 21 octets

Format **`>hhhhbBhhhhbBB`** (h = int16, b = int8, B = uint8, sans padding).

| Offset | Taille | Champ | Publication |
|---:|---:|---|---|
| 0 | 2 | ID moteur gauche | `MotorState.can_id` |
| 2 | 2 | Position gauche (°) | `pos_deg`, puis `pos_rad` tronqué en entier |
| 4 | 2 | Courant gauche | `cur_a` |
| 6 | 2 | Vitesse gauche (ERPM/10) | `spd_erpm` = valeur × 10 × (−1) |
| 8 | 1 | Température gauche | `temp_c` |
| 9 | 1 | Erreur gauche | `err` |
| 10–19 | 10 | Mêmes champs, moteur droit | Signe +1 |
| 20 | 1 | État PLC | 0 → Arret_Urgence, 1 → Stop, 2 → Start, 3 → Idle |

Publications : `/motor_left_state`, `/motor_right_state` (horodatés à la réception) et `/plc_state` (seulement aux changements, durabilité transient local).

Watchdog : sans retour moteur depuis 0,2 s, `plc_com` republie le dernier état connu avec vitesse et courant nuls.

## Points à connaître

- Un `can_id` à 0 signifie que le PLC ne voit plus le moteur : la machine d’états passe en urgence.
- Le retour PLC `3` est publié `Idle` : une demande Autonome/Manuel reste alors en attente jusqu’au retour du PLC en `Start` ([Machine d’états](Commande-et-etats)).
- `pos_rad` est un entier (radians tronqués) et n’est pas utilisé par l’odométrie.
- Les constantes CAN (`can0`, `CAN_PACKET_SET_RPM`) de `constants.py` sont des reliquats : c’est le PLC qui parle au bus CAN.

Sources : `minos_hardware/minos_hardware/plc_com.py`, `config/constants.py`; messages dans [minos_interfaces](Package-minos_interfaces).
