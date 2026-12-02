# Chaîne des vitesses et machine d’états

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Routage des commandes de vitesse

```mermaid
flowchart TD
  nav2(["Nav2 <br>(Collision&nbspmonitor)"])
  nav_cmd["<span style='white-space: nowrap'>/cmd_vel_nav_safe</span>"]
  mux(["twist_mux"])
  joy(["Manette"])
  joy_cmd["<span style='white-space: nowrap'>/cmd_vel_joy</span>"]
  key(["Clavier"])
  key_cmd["<span style='white-space: nowrap'>/cmd_vel_teleop</span>"]
  student(["Code étudiant"])
  stu_cmd["<span style='white-space: nowrap'>/cmd_vel_student</span>"]
  Cmd["<span style='white-space: nowrap'>/cmd_vel</span>"]
  plc(["PLC"])
  gz(["Gazebo"])
  sm(["Machine à états"])
  sm_cmd["<span style='white-space: nowrap'>/cmd_vel_state_mach</span>"]

  nav2 --> nav_cmd;
  nav_cmd --> mux;
  joy --> joy_cmd;
  joy_cmd --> mux;
  key --> key_cmd;
  key_cmd --> mux
  student --> stu_cmd;
  stu_cmd --> mux;
  mux --> Cmd;
  Cmd -- robot réel --> sm;
  Cmd -- simulation --> gz;
  sm --> sm_cmd;
  sm_cmd --> plc;
```

## Priorités et verrous du mux

Configuration : `minos_bringup/config/twist_mux.yaml` (lancé par les deux bringups avec `twist_mux:=true`). La manette et le clavier ont la priorité pour reprendre la main en tout temps. Aucun nœud ne publie encore sur `/cmd_vel_student`.

| Source | Topic | Priorité | Expiration |
|---|---|---:|---:|
| Manette | `/cmd_vel_joy` | 100 | 0,2 s |
| Clavier | `/cmd_vel_teleop` | 90 | 0,5 s |
| Code étudiant | `/cmd_vel_student` | 20 | 0,5 s |
| Navigation | `/cmd_vel_nav_safe` | 10 | 0,5 s |

Un verrou actif (`true`) bloque toutes les sources de priorité inférieure à la sienne.

| Verrou | Topic | Priorité | Actif en |
|---|---|---:|---|
| Urgence | `/emergency_stop_lock` | 200 | Arret_Urgence (réel) |
| Stop | `/block_stop` | 190 | Start, Stop (et Arret_Urgence en simulation) |
| Blocage autonome | `/block_autonome` | 85 | Manuel : bloque le code étudiant et Nav2 |

## États et transitions

| États | Signification |
|---|---|
| `Start` | État neutre au démarrage, moteurs bloqués |
| `Manuel` | Seules la manette et le clavier passent |
| `Autonome` | Toutes les sources passent (Nav2, code étudiant…) |
| `Stop` | Moteurs bloqués, suit le Stop du PLC |
| `Arret_Urgence` | Tout est bloqué; sortie seulement par Fin d’urgence |

| Demande | Origine autorisée | Destination |
|---|---|---|
| Autonome / Manuel | Start, Manuel, Autonome | Autonome / Manuel (voir condition PLC ci-dessous) |
| Start (Fin) | Autonome, Manuel, Stop | Start |
| Stop | Tout état sauf Arret_Urgence | Stop |
| Urgence | Tout état | Arret_Urgence |
| Fin d’urgence | Arret_Urgence | Start |

Sources des demandes : panneau RViz (`/minos/state_request`), clavier (`/key_state`), manette (`/joy`), `/manuel_active` (Start → Manuel). Un refus est publié sur `/minos/state_info`.

**Condition PLC (réel)** : Autonome/Manuel est accepté tout de suite si `/plc_state` vaut `Start`; mis en attente (10 s max, annulable) si le PLC est dans un autre état (ex. `Idle`); refusé si le PLC est inconnu, en `Stop` ou en `Arret_Urgence`. Le robot suit aussi le PLC : PLC en urgence → `Arret_Urgence`, PLC en Stop → `Stop`, PLC qui quitte Stop → `Start`.

## Autorisation et arrêt (réel)

La machine ne relaie `/cmd_vel` vers `/cmd_vel_state_mach` qu’en Manuel/Autonome et si le PLC est en `Start`. Sinon la commande est ignorée; `plc_com` ramène alors la consigne à zéro après 0,5 s sans commande, avec une rampe de 1,5 m/s².

## Surveillance (réel)

Timer à 10 Hz, actif 3 s après le démarrage. Déclenchent un arrêt d'urgence :

- moteur gauche ou droit avec `can_id = 0` (le PLC ne voit plus le moteur);
- image caméra vide ou de taille nulle, ou plus d’image depuis 15 s;
- scan lidar vide ou invalide, ou plus de scan depuis 5 s.

Un capteur n’est surveillé qu’après son premier message.

## Limite de vitesse

Le clavier (+/−) et le panneau RViz demandent une limite sur `/minos/linear_speed_limit/request`. La machine d’états la vérifie (0,05 à 0,5 m/s; pas d’augmentation pendant une urgence) et la publie sur `/approved`; `plc_com` l’applique (linéaire et angulaire réduits du même facteur), la confirme sur `/minos/linear_speed_limit` et l’envoie à Nav2 sur `/speed_limit`. Au démarrage, la limite vaut 0,5 m/s.

## Simulation

`sim_state_machine` (lancée par `sim.launch.py`) applique les mêmes états, sans PLC, sans manette/clavier et sans surveillance des capteurs. Elle ne lit que `/minos/state_request` et impose l’état par les verrous `/block_stop` et `/block_autonome`.

## Vérifier le circuit

```bash
ros2 topic echo /robot_state
ros2 topic echo /minos/state_info --qos-durability transient_local
ros2 topic info /cmd_vel_nav_safe --verbose
ros2 node info /twist_mux
```
