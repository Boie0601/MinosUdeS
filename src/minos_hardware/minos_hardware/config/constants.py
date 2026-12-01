import math

# ------------------------------------------------------------------
# Constantes partagées par les nœuds de minos_hardware
# (plc_com, motor_to_odom, state_machine, key_controller...).
# ------------------------------------------------------------------

# ---- Géométrie du robot ----
# Distance entre les deux roues motrices (entraxe), utilisée pour la
# cinématique différentielle (cmd_vel -> vitesse des roues, et l'inverse).
DISTANCE_ENTRE_ROUES = 0.334  # m
RAYON_ROUE = 0.04931  # m

# ---- Facteurs de conversion ----
# rad/s -> tours/minute (RPM).
RAD_S_TO_RPM = 60 / (2 * math.pi)

# ---- Sens de rotation des moteurs ----
# Les deux moteurs sont montés en miroir : pour avancer, le moteur gauche
# doit tourner dans le sens inverse du moteur droit.
LEFT_MOTOR_DIRECTION = -1
RIGHT_MOTOR_DIRECTION = 1

# ---- Paramètres des moteurs ----
# POLE_PAIRS : nombre de paires de pôles du moteur, sert à convertir la
#              vitesse mécanique en vitesse électrique (ERPM = RPM * POLE_PAIRS).
# GEAR_RATIO : rapport de réduction entre le moteur et la roue
#              (le moteur tourne GEAR_RATIO fois plus vite que la roue).
POLE_PAIRS = 14.0
GEAR_RATIO = 6.0

# ---- Limites de la vitesse linéaire réglable en cours d'exécution ----
# Bornes acceptées pour la limite de vitesse (clavier, panneau RViz, Nav2).
# MIN_LINEAR_SPEED_LIMIT : jamais 0, car pour Nav2 une limite de 0 veut dire
#                          « pas de limite ».
# MAX_LINEAR_SPEED_LIMIT : limite maximale, et valeur appliquée au démarrage
#                          par plc_com. Doit rester >= desired_linear_vel de
#                          FollowPath dans minos_navigation/config/nav2_params.yaml
#                          (actuellement 0.2 m/s).
MIN_LINEAR_SPEED_LIMIT = 0.05  # m/s
MAX_LINEAR_SPEED_LIMIT = 0.5  # m/s

# ---- Identifiants des variateurs (drives) ----
# IDs CAN des deux moteurs : DRIVE_BASE_ID + numéro du variateur.
# Utilisés ici seulement pour l'affichage (log de motor_to_odom) ; c'est le
# PLC qui parle directement au bus CAN.
DRIVE_RIGHT_ID = 1
DRIVE_LEFT_ID = 2
DRIVE_BASE_ID = 0x2900

LEFT_CAN_ID = DRIVE_BASE_ID + DRIVE_LEFT_ID
RIGHT_CAN_ID = DRIVE_BASE_ID + DRIVE_RIGHT_ID

# ---- Configuration CAN ----
# Reliquat de l'ancienne communication CAN directe (avant le PLC) :
# CHANNEL = interface CAN Linux, CAN_PACKET_SET_RPM = commande « consigne de
# vitesse » du variateur. Encore importés par plc_com, mais plus utilisés.
CHANNEL = "can0"
CAN_PACKET_SET_RPM = 3
