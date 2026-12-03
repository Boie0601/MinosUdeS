# Téléopération au clavier et à la manette

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Choisir un seul chemin de commande

| Outil | Commande | Sortie |
|---|---|---|
| Clavier Minos | `ros2 run minos_hardware key_controller` | Réel : `/cmd_vel_teleop` (vers twist_mux) <br> Simulation (`/clock` présent) : `/cmd_vel` direct |
| Manette | `teleop:=true` dans le bringup, ou `ros2 launch minos_teleop teleop.launch.py` | `/cmd_vel_joy` (vers twist_mux) |

Le twist_mux est lancé par les deux bringups ([Commande et états](Commande-et-etats)).

## Clavier Minos

Lancer dans un terminal interactif et le garder sélectionné. Les constantes sont dans `minos_hardware/key_controller.py`.

| Touche | Effet |
|---|---|
| W / S | Consigne linéaire +/− 0,2 m/s par appui, bornée à ±0,5 m/s |
| A / D | Consigne angulaire +/− 0,3 rad/s, bornée à ±0,3 rad/s |
| Espace | Arrêt immédiat (consignes à zéro, sans rampe) |
| + (ou =) / − | Demande d'augmenter / diminuer la limite de vitesse de 0,05 m/s |
| P | Demande `Manuel` |
| O | Demande `Autonome` |
| U | Arrêt d'urgence |
| Y | Fin d’urgence (retour en `Start`) |
| T | `Stop` |
| R | Retour en `Start` (et commande remise à zéro) |

La consigne reste active quand on relâche la touche; elle est publiée à 10 Hz avec une rampe de 0,2 m/s² et 0,2 rad/s². En `Arret_Urgence`, le clavier n'envoie plus de vitesse. La limite de vitesse n'est appliquée qu'après confirmation sur `/minos/linear_speed_limit`. La touche X, annoncée au démarrage, est désactivée.

## Manette

Configuration : `minos_teleop/config/joystick.yaml` (faite avec une manette Xbox 360; une autre manette peut demander d'autres index).

| Fonction | Bouton |
|---|---|
| Homme mort (obligatoire pour bouger) | `LB` (index 4) |
| Turbo (rotation ×2) | `RB` (index 5) |
| Avancer / reculer | Stick gauche vertical (0,5 m/s max) |
| Tourner | Stick gauche horizontal (0,5 rad/s, 1,0 en turbo) |

Boutons lus par la machine d’états (robot réel seulement) :

| Mode | Bouton | Index |
|---|---|---|
| Autonome | `A` | 0 |
| Manuel | `B` | 1 |
| Urgence | `Logo` | 8 |
| Fin urgence | `Start` | 7 |

`teleop.launch.py` publie aussi une fois `/manuel_active=true`, ce qui fait passer la machine réelle de `Start` à `Manuel`. En simulation, choisir `Manuel` dans le panneau RViz.

## Diagnostiquer une absence de mouvement

1. `/joy` ou `/cmd_vel_teleop` reçoit-il des messages ? (LB enfoncé pour la manette)
2. `/robot_state` est-il `Manuel` ou `Autonome` ? Sinon les verrous du mux bloquent.
3. `/cmd_vel` puis `/cmd_vel_state_mach` (réel) sont-ils publiés ?
4. `/plc_state` vaut-il `Start` ? Les deux connexions TCP sont-elles établies ?

Ne pas publier directement sur `/cmd_vel_state_mach` : cela contourne la machine d’états.
