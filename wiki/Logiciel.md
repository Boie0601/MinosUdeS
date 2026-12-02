# Logiciel — Documentation technique

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

La partie logicielle de MINOS est une architecture ROS 2 Jazzy exécutée sur l'IPC du robot. Elle couvre l'acquisition des capteurs, le filtrage de l'odométrie (EKF), la cartographie et la localisation (RTAB-Map), la navigation autonome (Nav2), la simulation Gazebo et la gestion des modes du robot selon l'état du PLC.

Deux points d'entrée suffisent pour démarrer :

```bash
ros2 launch minos_bringup sim.launch.py      # simulation Gazebo
ros2 launch minos_bringup robot.launch.py    # robot réel
```

## Commencer selon son objectif

| Objectif | Parcours |
|---|---|
| Installer sur une machine neuve | [Prérequis](Prérequis) → [Installer ROS 2](Installation-ROS2) → [Installer et compiler Minos](Installation-Minos) |
| Voir et piloter le modèle | [Simulation pas à pas](Simulation) |
| Démarrer le robot physique | [Réseau et matériel](Reseau-et-materiel) → [Robot réel](Robot-reel) |
| Comprendre le circuit des données | [Architecture](Architecture) → [Topics](Topics-et-interfaces) → [TF et EKF](TF-et-odometrie) |
| Faire puis conserver une carte | [SLAM et cartes](SLAM-et-cartes) |
| Reprendre une carte | [Localisation](Localisation) |
| Envoyer un objectif | [Navigation](Navigation) |
| Lancer la démo avec le bras UR | [Démo aller-retour](Exploration-et-demo) |
| Vérifier une installation | [Validation progressive](Validation-pas-a-pas) |
| Modifier le logiciel | [Packages](Packages) → [Développement](Developpement) → [État du code](Etat-du-code) |
| Modifier ce wiki | [Publication du wiki](Publication-du-wiki) |
