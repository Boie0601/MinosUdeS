# Fonctionnement électrique du robot

## Vue d'ensemble

L'architecture électrique du système repose sur un robot autonome mobile (AMR) servant de plateforme principale. Celui-ci fournit l'alimentation nécessaire aux différents modules électroniques et assure les communications entre les composantes du projet. Les principaux éléments reliés au robot sont un ordinateur industriel (IPC), un automate programmable industriel (PLC), deux moteurs, un capteur lidar, une caméra RGBD, un scanneur de sécurité ainsi qu'un IMU.
## Distribution de l'énergie

L'énergie électrique est fournie par la batterie du robot. Cette énergie est distribuée aux différents équipements embarqués grâce à un système de conversion et de protection électrique permettant d'obtenir les niveaux de tension requis par chacun des composants. Des dispositifs de sécurité, tels que des fusibles et des interrupteurs de protection, assurent la fiabilité du système. Les tensions présentent dans le robot sont le 48 Vdc de la batterie, le 24 Vdc du Power Supply (48-24) et le 5 Vdc du Power Supply (24-5). 

## Ordinateur industriel (IPC)

L'ordinateur industriel constitue l'unité principale de traitement. Il exécute les logiciels de navigation et de contrôle  du robot. Il reçoit les informations provenant des capteurs, traite les données en temps réel et transmet les commandes aux différents actionneurs.

## Automate programmable (PLC)

L'automate programmable industriel (PLC) assure la gestion des entrées et sorties ainsi que le contrôle des fonctions industrielles du système. Il permet d'interfacer le robot avec les équipements externes tout en garantissant une exécution fiable et sécuritaire des opérations. Il effectue la gestion bas niveau du système et s'assure que le robot est sécuritaire en tout temps.

## Capteur lidar - Caméra RGBD - IMU

Les trois capteurs sont branchés sur les ports USB du IPC, sauf le port d'alimentation du lidar qui lui est branché directement sur le power supply 5 Vdc. Ces capteurs sont utilisés pour localiser le robot dans l'environnement et sont donc directement connectés au IPC.

## Commande du moteur

Le moteur est piloté à partir de consignes générées par l'ordinateur industriel, qui sont transmises au PLC qui les transmet par la suite aux moteurs. Les deux moteurs sont alimentés directement à partir du 48 Vdc de la batterie et la communication s'effectue en CAN bus.

## Communication ROS2

L'ensemble des composantes logicielles communique à l'aide du middleware ROS2 (Robot Operating System 2). Cette infrastructure permet l'échange de données entre les capteurs, les algorithmes de navigation et les actionneurs. ROS2 facilite également le développement modulaire du projet et l'intégration de nouvelles fonctionnalités.

