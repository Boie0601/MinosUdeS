# Préparer le réseau et le matériel réel

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Liaison IPC – PLC

ROS 2 utilise DDS entre les ordinateurs. Le PLC, lui, communique avec l'IPC par **deux connexions TCP** dont l'IPC est le serveur ([Protocole](Protocole-PLC)).

| Élément | Valeur (dans `plc_com.py`) |
|---|---|
| Adresse d’écoute de l'IPC | `192.168.0.2` |
| Port où le PLC envoie ses états et retours moteurs | TCP `2005` |
| Port où l'IPC envoie les consignes au PLC | TCP `2000` |
| Rôle du PLC | Client des deux sockets; il relaie les consignes aux variateurs (CAN) |

L'adresse `192.168.0.2` doit exister sur l'IPC (interface reliée au réseau du robot, voir [Architecture Ethernet](Architecture-Ethernet)) :

```bash
ip -br addr
ss -ltnp '( sport = :2000 or sport = :2005 )'   # après le lancement
ss -tnp  '( sport = :2000 or sport = :2005 )'   # connexions établies avec le PLC
```

`Cannot assign requested address` : l'adresse n'est pas locale. `Address already in use` : une autre instance de `plc_com` tourne déjà.

## Ports série

| Appareil | Port configuré | Fichier |
|---|---|---|
| Lidar RPLIDAR A2M12 | `/dev/ttyUSB0`, 256000 bauds | `sllidar_ros2/launch/sllidar_a2m12_launch.py` |
| IMU TM151 | `/dev/ttyACM0`, 115200 bauds | `imu/config/params.yaml` |

```bash
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyACM*
groups
```

Ces noms peuvent changer à la reconnexion; préférer `/dev/serial/by-id/...`. Si les droits manquent : `sudo usermod -aG dialout "$USER"`, puis rouvrir la session. Le dossier `sllidar_ros2/scripts` contient des règles udev pour le lidar.

## Poste de visualisation distant

Utiliser la même version ROS, le même workspace compilé (pour `minos_interfaces`, le panneau RViz et les meshes) et le même `ROS_DOMAIN_ID` sur les deux machines, **avant** de lancer les nœuds :

```bash
export ROS_DOMAIN_ID=42          # exemple, à choisir par l'équipe
ros2 daemon stop; ros2 daemon start
ros2 node list
```

Utiliser un autre domaine pour une simulation lancée en même temps. Synchroniser les horloges des machines (`timedatectl status`). Préférer l'Ethernet au Wi-Fi pour les images.
