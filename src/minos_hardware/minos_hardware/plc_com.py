#!/usr/bin/env python3
import math
import select
import socket
import struct
import threading
import time
import signal

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64
from std_msgs.msg import String
from minos_interfaces.msg import MotorState
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException

from minos_hardware.config.constants import (
    CAN_PACKET_SET_RPM,
    DISTANCE_ENTRE_ROUES,
    DRIVE_BASE_ID,
    DRIVE_LEFT_ID,
    DRIVE_RIGHT_ID,
    LEFT_MOTOR_DIRECTION,
    MAX_LINEAR_SPEED_LIMIT,
    MIN_LINEAR_SPEED_LIMIT,
    POLE_PAIRS,
    RAD_S_TO_RPM,
    RAYON_ROUE,
    RIGHT_MOTOR_DIRECTION,
    GEAR_RATIO,
)


# ------------------------------------------------------------------
# Connexion TCP avec le PLC
# ------------------------------------------------------------------
# Le PC est SERVEUR, le PLC se connecte comme client sur deux ports :
#   PORT_recv (2005) : le PLC envoie le retour des moteurs et son état.
#   PORT_send (2000) : on envoie au PLC les consignes des roues et l'état.
# HOST_* = adresse IP du PC sur le réseau du PLC (le pont br0).
HOST_recv = "192.168.0.2"
#HOST = "0.0.0.0"  # écoute sur toutes les interfaces
PORT_recv = 2005

HOST_send = "192.168.0.2"
#HOST = "0.0.0.0"  # écoute sur toutes les interfaces
PORT_send = 2000

# Accélération max. par roue (m/s²). Filet de sécurité seulement : volontairement
# au-dessus des limites d'accélération de Nav2 pour ne pas les fausser.
ACC_MAX = 1.5
# Watchdog des commandes : si aucune commande n'est reçue depuis CMD_TIMEOUT (s),
# la consigne est ramenée à zéro (le robot s'arrête en suivant la rampe).
CMD_TIMEOUT = 0.5
# Watchdog du retour moteur : si le PLC n'envoie plus de retour moteur depuis
# MOTOR_STATE_TIMEOUT (s), on publie une vitesse nulle.
MOTOR_STATE_TIMEOUT = 0.2


class PlcCommunication(Node):
    """
    Pont entre ROS et le PLC.

    ROS -> PLC : s'abonne à /cmd_vel_state_mach (geometry_msgs/Twist, publié
                 par la machine à états), convertit en ERPM pour chaque roue
                 (avec rampe d'accélération et limite de vitesse) et envoie au
                 PLC à 20 Hz, avec le code de l'état de /robot_state.
    PLC -> ROS : publie /motor_left_state, /motor_right_state et /plc_state.
    """

    def __init__(self):
        super().__init__("cmd_vel_twiststamped_subscriber")

        # 1. État de la connexion et synchronisation
        self.conn_rx = None  # Client PLC connecté sur PORT_recv (2005), on y lit le retour moteur
        self.conn_tx = None  # Client PLC connecté sur PORT_send (2000), on y envoie les consignes
        self.lock = threading.Lock()  # protège conn_rx / conn_tx (partagés avec le thread TCP)
        self.rx_buffer = bytearray()  # octets reçus pas encore décodés (trame incomplète)
        self.stop_thread = False

        self.previous_cmd_time = time.monotonic()  # pour le dt de la rampe d'accélération
        self.last_cmd_rx_time = time.monotonic()  # heure de la dernière commande reçue (watchdog)

        # Vitesses actuelles des roues après la rampe (m/s)
        self.v_left_ms = 0.0
        self.v_right_ms = 0.0
        # Limite de vitesse linéaire appliquée (m/s), au max. au démarrage
        self.linear_speed_limit = MAX_LINEAR_SPEED_LIMIT

        # 2. QoS et Publishers / Subscribers
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Retour des moteurs (lu par motor_to_odom et la machine à états)
        self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state', 10)
        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state', 10)

        # Watchdog retour moteur : si le PLC n'envoie plus de trames (Stop, arrêt d'urgence,
        # déconnexion), on republie le dernier état connu avec une vitesse nulle pour que
        # l'odométrie n'intègre pas la dernière vitesse reçue à l'infini.
        self.motor_lock = threading.Lock()
        self.last_motor_rx_time = time.monotonic()
        self.last_msg_l = None
        self.last_msg_r = None
        self.motor_watchdog_timer = self.create_timer(0.05, self.motor_state_watchdog)

        # /plc_state en TRANSIENT_LOCAL (« latched ») : un nœud qui démarre plus
        # tard reçoit quand même le dernier état du PLC.
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_plc_state = self.create_publisher(String, 'plc_state', latched_qos)

        # État de la machine à états (reçu sur /robot_state), envoyé au PLC
        self.robot_state = "Start"
        self.last_plc_state = None  # dernier état PLC publié (on ne republie que s'il change)

        # État de la machine à états -> code envoyé au PLC.
        # Manuel et Autonome donnent le même code (3) : pour le PLC, les deux
        # veulent dire « les moteurs peuvent bouger ».
        self.state_map = {
            "Arret_Urgence": 0,
            "Stop": 1,
            "Start": 2,
            "Autonome": 3,
            "Manuel": 3,
        }

        # Code reçu du PLC -> nom de l'état publié sur /plc_state
        self.state_reverse_map = {
            0: "Arret_Urgence",
            1: "Stop",
            2: "Start",
            3: "Idle"
        }

        self.sub_state = self.create_subscription(String, 'robot_state', self.robot_state_callback, qos)

        # Commande de vitesse filtrée par la machine à états (seulement en Manuel / Autonome)
        self.sub = self.create_subscription(Twist, "/cmd_vel_state_mach", self.twist_callback, qos)

        # Limite de vitesse :
        #   /minos/linear_speed_limit/approved (machine à états) -> appliquée ici
        #   -> confirmée sur /minos/linear_speed_limit et transmise à Nav2 sur /speed_limit.
        # Republiée chaque seconde pour les nœuds qui démarrent plus tard.
        self.speed_limit_sub = self.create_subscription(
            Float64, "/minos/linear_speed_limit/approved", self.speed_limit_callback, 10)
        self.speed_limit_pub = self.create_publisher(
            Float64, "/minos/linear_speed_limit", 10)
        self.nav2_speed_limit_pub = self.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.speed_limit_timer = self.create_timer(1.0, self.publish_speed_limit)

        # Dernière commande reçue (None tant qu'aucune commande n'est arrivée)
        self.lin = None
        self.ang = None

        # Envoi des consignes au PLC à fréquence fixe
        freq_send = 20.0  # Hz
        self.send_freq = 1.0 / freq_send  # Intervalle en secondes
        self.send_timer = self.create_timer(self.send_freq, self.send_to_plc)

        # 3. Configuration des serveurs TCP (réception + envoi PLC)
        # Sockets non bloquants : le thread de réception les surveille avec select().
        self.serv_sock_recv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.serv_sock_send = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.comm_thread = None
        try:
            # SO_REUSEADDR : permet de relancer le nœud tout de suite sans
            # attendre que l'OS libère les ports.
            for s in (self.serv_sock_recv, self.serv_sock_send):
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

            self._bind_with_retry(self.serv_sock_recv, HOST_recv, PORT_recv)
            self.serv_sock_recv.listen(1)
            self.serv_sock_recv.setblocking(False)

            self._bind_with_retry(self.serv_sock_send, HOST_send, PORT_send)
            self.serv_sock_send.listen(1)
            self.serv_sock_send.setblocking(False)
        except OSError:
            # Libère les sockets déjà créés avant de propager l'erreur
            self.serv_sock_recv.close()
            self.serv_sock_send.close()
            raise

        # 4. Lancement du thread TCP (accepte les connexions du PLC et lit ses trames).
        # L'envoi, lui, se fait dans le timer send_to_plc.
        self.comm_thread = threading.Thread(target=self.tcp_receiver_loop, daemon=True)
        self.comm_thread.start()

        self.get_logger().info(f"Serveur PLC prêt sur {HOST_recv}:{PORT_recv}. Thread de réception lancé.")
        self.get_logger().info(f"Serveur PLC prêt sur {HOST_send}:{PORT_send}. Thread d'envoi lancé.")

        # Ancienne version de l'envoi (gardée pour référence, n'est pas exécutée) :
        """# Variable pour stocker la dernière commande reçue de ROS
        self.last_payload = struct.pack(">ii", 0, 0)

        # Création d'un timer pour envoyer au PLC à une fréquence fixe (ex: 20Hz = 0.05s)
        self.send_freq = 0.05  # 20 Hz
        self.send_timer = self.create_timer(self.send_freq, self.send_to_plc)

        self.get_logger().info(f"Envoi au PLC configuré à {1/self.send_freq} Hz")"""

    # Essaie de lier le socket au port, jusqu'à `tries` fois (le port peut être
    # encore occupé quelques secondes après l'arrêt d'une instance précédente).
    def _bind_with_retry(self, sock, host, port, tries=5, delay=1.0):
        for i in range(tries):
            try:
                sock.bind((host, port))
                return
            except OSError as e:
                self.get_logger().error(f"bind {host}:{port} échoué ({e}), essai {i+1}/{tries}")
                if i == tries - 1:
                    raise
                time.sleep(delay)

    def mech_rpm_to_erpm(self, mech_rpm: float) -> int:
        """
        Convertit une vitesse mécanique du moteur (RPM) en vitesse électrique (ERPM).
        ERPM = RPM mécanique * POLE_PAIRS, bornée à ±100 000.
        """
        erpm = int(round(mech_rpm * POLE_PAIRS))
        return max(-100_000, min(100_000, erpm))

    def twist_callback(self, msg: Twist):
        """Mémorise la dernière commande reçue. L'envoi au PLC se fait dans send_to_plc (20 Hz)."""
        self.lin = msg.linear
        self.ang = msg.angular
        self.last_cmd_rx_time = time.monotonic()  # pour le watchdog CMD_TIMEOUT

    # Nouvelle limite approuvée par la machine à états : on la vérifie, on
    # l'applique, puis on confirme sur /minos/linear_speed_limit.
    def speed_limit_callback(self, msg: Float64):
        if not math.isfinite(msg.data) or not MIN_LINEAR_SPEED_LIMIT <= msg.data <= MAX_LINEAR_SPEED_LIMIT:
            self.get_logger().error(
                f"Limite de vitesse invalide: {msg.data}; "
                f"valeurs permises: {MIN_LINEAR_SPEED_LIMIT} à {MAX_LINEAR_SPEED_LIMIT} m/s")
            return
        # L'état et l'approbation arrivent sur des topics séparés : une approbation
        # faite avant l'arrêt d'urgence peut arriver en retard. Pendant l'urgence,
        # on refuse donc toute augmentation de la limite.
        if self.robot_state == "Arret_Urgence" and msg.data > self.linear_speed_limit:
            self.get_logger().warn(
                "Limite approuvée ignorée pendant l'arrêt d'urgence; "
                "publication de la limite actuellement appliquée."
            )
            self.publish_speed_limit()
            return
        self.linear_speed_limit = msg.data
        self.publish_speed_limit()

    # Publie la limite appliquée : confirmation pour la machine à états / le
    # clavier, et limite absolue (en m/s, pas en %) pour Nav2.
    def publish_speed_limit(self):
        self.speed_limit_pub.publish(Float64(data=self.linear_speed_limit))
        nav_limit = SpeedLimit()
        nav_limit.header.stamp = self.get_clock().now().to_msg()
        nav_limit.percentage = False
        nav_limit.speed_limit = self.linear_speed_limit
        self.nav2_speed_limit_pub.publish(nav_limit)

    def robot_state_callback(self, msg: String):
        try:
            self.robot_state = str(msg.data)
        except Exception:
            self.get_logger().error(f"Invalid robot_state message: {msg}")

    # ------------------------------------------------------------------
    # Envoi au PLC (timer à 20 Hz)
    # ------------------------------------------------------------------
    # Trame envoyée : ">iii" (big-endian, 3 entiers 32 bits signés) =
    #   ERPM roue gauche, ERPM roue droite, code d'état (voir state_map).
    # La trame est envoyée même sans commande (vitesses à 0) pour que le PLC
    # reçoive toujours le code d'état.
    def send_to_plc(self):
        connection = self.conn_tx
        if connection is None:
            return  # PLC pas encore connecté sur le port d'envoi

        # État inconnu -> 0 (Arret_Urgence) par sécurité
        state_code = self.state_map.get(self.robot_state, 0)

        state_code = self.state_map.get(self.robot_state, 0)

        if self.lin is None or self.ang is None:
            # Aucune commande reçue depuis le démarrage : vitesses nulles
            v_left_erpm = 0
            v_right_erpm = 0
            #return  # On n'a pas encore reçu de commande, on ne fait rien
        else:
            # Temps écoulé depuis le dernier envoi
            current_time = time.monotonic()
            delta_time = current_time - self.previous_cmd_time
            self.previous_cmd_time = current_time
            # Évite un saut important après une pause de communication
            delta_time = max(0.0, min(delta_time, 0.1))

            # Dernière commande reçue (Twist)
            lin = self.lin
            ang = self.ang

            # Watchdog : consigne à zéro si plus de commande reçue depuis CMD_TIMEOUT
            if current_time - self.last_cmd_rx_time > CMD_TIMEOUT:
                v_left_ms_des = 0.0
                v_right_ms_des = 0.0
                #self.get_logger().warn("Aucune commande reçue, arrêt du robot.", throttle_duration_sec=1.0)
            else:
                # Limite de vitesse : on réduit linéaire ET angulaire du même
                # facteur pour garder la même courbure de trajectoire.
                scale = min(1.0, self.linear_speed_limit / abs(lin.x)) if lin.x else 1.0
                linear = lin.x * scale
                angular = ang.z * scale
                # Cinématique différentielle : (v, w) -> vitesse de chaque roue (m/s)
                v_left_ms_des = linear - angular * DISTANCE_ENTRE_ROUES / 2
                v_right_ms_des = linear + angular * DISTANCE_ENTRE_ROUES / 2

            # +++++++++++++++++++ RAMPE d'accélération +++++++++++++++++++
            # Variation de vitesse max. permise pendant ce cycle
            max_delta_v = ACC_MAX * delta_time

            left_error = v_left_ms_des - self.v_left_ms
            right_error = v_right_ms_des - self.v_right_ms

            # Les deux roues sont mises à l'échelle ensemble pour préserver la courbure
            # (si chaque roue était limitée séparément, le robot irait tout droit
            # au début d'un virage puis tournerait brusquement).
            largest_error = max(abs(left_error), abs(right_error))
            if largest_error <= max_delta_v:
                scale = 1.0
            else:
                scale = max_delta_v / largest_error

            self.v_left_ms += left_error * scale
            self.v_right_ms += right_error * scale

            # +++++++++++++++++++ FIN RAMPE d'accélération +++++++++++++++++++

            # m/s (roue) -> rad/s (roue) -> RPM (roue) -> RPM mécanique du moteur
            # (x GEAR_RATIO), avec le sens de rotation de chaque moteur.
            v_left_rpm = (self.v_left_ms / RAYON_ROUE) * RAD_S_TO_RPM * LEFT_MOTOR_DIRECTION * GEAR_RATIO
            v_right_rpm = (self.v_right_ms / RAYON_ROUE) * RAD_S_TO_RPM * RIGHT_MOTOR_DIRECTION * GEAR_RATIO


            # Version sans rampe (consigne appliquée directement) :
            # v_left_rpm = (v_left_ms_des / RAYON_ROUE) * RAD_S_TO_RPM * LEFT_MOTOR_DIRECTION * GEAR_RATIO
            # v_right_rpm = (v_right_ms_des / RAYON_ROUE) * RAD_S_TO_RPM * RIGHT_MOTOR_DIRECTION * GEAR_RATIO


            # RPM mécanique -> ERPM (unité attendue par le PLC / les variateurs)
            v_left_erpm = self.mech_rpm_to_erpm(v_left_rpm)
            v_right_erpm = self.mech_rpm_to_erpm(v_right_rpm)
        payload = struct.pack(">iii", int(v_left_erpm), int(v_right_erpm), int(state_code))

        try:
            #with self.lock: # On sécurise l'accès à la socket
            connection.sendall(payload)
            # Re-décodage de la trame (debug seulement, pour vérifier les valeurs)
            verif = struct.unpack(">iii", payload)
            # self.get_logger().info(f"Valeurs re-décodées: L={verif[0]}, R={verif[1]}")
        except Exception as e:
            # Envoi impossible (PLC déconnecté) : on ferme la connexion et on
            # attend que le PLC se reconnecte.
            # self.get_logger().error(f"Erreur envoi PLC : {e}")
            self._drop_conn("conn_tx")



    # ------------------------------------------------------------------
    # Thread TCP : accepte les connexions du PLC et lit ses trames
    # ------------------------------------------------------------------
    def tcp_receiver_loop(self):
        MSG_SIZE = 21  # 21 octets pour le format '>hhhhbBhhhhbBB'

        while rclpy.ok() and not self.stop_thread:
            # --- 1. GESTION DES CONNEXIONS (Accept) ---
            # On vérifie si l'un des deux serveurs a un client qui attend
            try:
                # On surveille les deux serveurs en même temps (attente max. 50 ms)
                readable, _, _ = select.select([self.serv_sock_recv, self.serv_sock_send], [], [], 0.05)

                for sock in readable:
                    if sock is self.serv_sock_recv and self.conn_rx is None:
                        # Le PLC se connecte sur PORT_recv = 2005 (RÉCEPTION)
                        new_conn, addr = self.serv_sock_recv.accept()
                        # Timeout court : recv() ne bloque pas la boucle
                        new_conn.settimeout(0.01)
                        with self.lock:
                            self.conn_rx = new_conn
                        self.get_logger().info(f"--- PLC CONNECTÉ RÉCEPTION (2000) : {addr} ---")

                    elif sock is self.serv_sock_send and self.conn_tx is None:
                        # Le PLC se connecte sur PORT_send = 2000 (ENVOI)
                        new_conn, addr = self.serv_sock_send.accept()
                        # Pas besoin de timeout court ici, on ne fait que du sendall
                        with self.lock:
                            self.conn_tx = new_conn
                        self.get_logger().info(f"--- PLC CONNECTÉ ENVOI (2005) : {addr} ---")
            except (ValueError, OSError) as e:
                # Sockets fermés pendant l'arrêt du nœud : on sort normalement
                if self.stop_thread:
                    break
                self.get_logger().error(f"Erreur select/accept : {e}")
            except Exception as e:
                self.get_logger().error(f"Erreur select/accept : {e}")

            # --- 2. LECTURE DES DONNÉES (PORT_recv = 2005 uniquement) ---
            if self.conn_rx:
                try:
                    chunk = self.conn_rx.recv(4096)
                    if not chunk:
                        # recv() vide = le PLC a fermé la connexion
                        self.get_logger().warn("Le PLC (Réception) s'est déconnecté.")
                        self._drop_conn("conn_rx")
                    else:
                        # TCP est un flux : on accumule et on découpe en trames
                        # de MSG_SIZE octets (une trame peut arriver en morceaux).
                        self.rx_buffer.extend(chunk)
                        while len(self.rx_buffer) >= MSG_SIZE:
                            msg = bytes(self.rx_buffer[:MSG_SIZE])
                            del self.rx_buffer[:MSG_SIZE]
                            self.process_plc_data(msg)
                except socket.timeout:
                    pass  # rien reçu pendant le timeout, normal
                except Exception as e:
                    self.get_logger().error(f"Erreur lecture port 2000 : {e}")
                    self._drop_conn("conn_rx")


    def process_plc_data(self, msg):
        """Décode une trame du PLC et publie l'état des moteurs et du PLC (appelé depuis le thread TCP)."""
        try:
            # 1. Décodage des 21 octets
            # Format : > (big-endian), h (short, 2 octets), b (int8), B (uint8)
            #   Moteur gauche (index 0 à 5)  : can_id, pos_deg, cur_a, spd, temp_c, err
            #   Moteur droit  (index 6 à 11) : can_id, pos_deg, cur_a, spd, temp_c, err
            #   Index 12 : code d'état du PLC (voir state_reverse_map)
            # Anciens formats (gardés pour référence) :
            #Va falloir mettre ca pour car_a data = struct.unpack(">IiiihhHIiiihhH", msg)
            #data = struct.unpack(">IiiihHIiiihH", msg)
            data = struct.unpack(">hhhhbBhhhhbBB", msg)

            # 2. Détails Moteur Gauche (Index 0 à 5)
            msg_l = MotorState()
            msg_l.stamp = self.get_clock().now().to_msg()
            msg_l.can_id = data[0]
            msg_l.pos_deg = data[1]
            # Attention : int() tronque les radians (pos_rad est un int16 dans MotorState)
            msg_l.pos_rad = int(math.radians(msg_l.pos_deg))
            msg_l.cur_a = data[2]
            # Le PLC envoie la vitesse en ERPM / 10 (pour tenir dans un short) :
            # on remet en ERPM et on corrige le sens du moteur.
            msg_l.spd_erpm = data[3] * LEFT_MOTOR_DIRECTION * 10
            msg_l.temp_c = data[4]
            msg_l.err = data[5]
            self.pub_left_motor.publish(msg_l)

            # 3. Détails Moteur Droit (Index 6 à 11)
            msg_r = MotorState()
            msg_r.stamp = self.get_clock().now().to_msg()
            msg_r.can_id = data[6]
            msg_r.pos_deg = data[7]
            msg_r.pos_rad = int(math.radians(msg_r.pos_deg))
            msg_r.cur_a = data[8]
            msg_r.spd_erpm = data[9] * RIGHT_MOTOR_DIRECTION * 10
            msg_r.temp_c = data[10]
            msg_r.err = data[11]
            self.pub_right_motor.publish(msg_r)

            # Mémorise le dernier retour pour le watchdog moteur
            with self.motor_lock:
                self.last_msg_l = msg_l
                self.last_msg_r = msg_r
                self.last_motor_rx_time = time.monotonic()

            # 4. État du PLC : publié seulement quand il change
            state_code = data[12]
            state_str = self.state_reverse_map.get(state_code, "Inconnu")
            if state_str != self.last_plc_state:
                self.last_plc_state = state_str
                self.pub_plc_state.publish(String(data=state_str))

            # self.get_logger().info(f"Message recu droit: {msg_r.can_id}, {msg_r.pos_deg}, {msg_r.pos_rad}, {msg_r.spd_erpm}, {msg_r.cur_a}, {msg_r.temp_c}, {msg_r.err}")
            # self.get_logger().info(f"Message recu gauche: {msg_l.can_id}, {msg_l.pos_deg}, {msg_l.pos_rad}, {msg_l.spd_erpm}, {msg_l.cur_a}, {msg_l.temp_c}, {msg_l.err}")


        except Exception as e:
            self.get_logger().error(f"Erreur lors du traitement des données PLC : {e}")


    def motor_state_watchdog(self):
        """Publie une vitesse nulle si aucun retour moteur n'est reçu depuis MOTOR_STATE_TIMEOUT."""
        with self.motor_lock:
            if time.monotonic() - self.last_motor_rx_time <= MOTOR_STATE_TIMEOUT:
                return
            last_l = self.last_msg_l
            last_r = self.last_msg_r

        if last_l is None or last_r is None:
            return  # Aucun retour reçu depuis le démarrage, rien à republier

        self.get_logger().warn(
            "Aucun retour moteur du PLC, publication d'une vitesse nulle.",
            throttle_duration_sec=1.0,
        )
        # Dernier état connu, mais avec vitesse et courant à zéro
        now = self.get_clock().now().to_msg()
        for last, pub in ((last_l, self.pub_left_motor), (last_r, self.pub_right_motor)):
            msg = MotorState()
            msg.stamp = now
            msg.can_id = last.can_id
            msg.pos_deg = last.pos_deg
            msg.pos_rad = last.pos_rad
            msg.cur_a = 0
            msg.spd_erpm = 0
            msg.temp_c = last.temp_c
            msg.err = last.err
            pub.publish(msg)

    def _drop_conn(self, name):
        """Ferme proprement une connexion client et remet l'attribut à None."""
        with self.lock:
            conn = getattr(self, name)
            setattr(self, name, None)
        if conn is not None:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                conn.close()
            except OSError:
                pass
        if name == "conn_rx":
            # Jette la trame partielle et force la republication de l'état
            # du PLC à la prochaine connexion.
            self.rx_buffer = bytearray()
            self.last_plc_state = None

    # Arrêt propre : arrête le thread TCP, ferme les connexions et les serveurs
    # (libère les ports pour la prochaine instance).
    def close_all(self):
        self.stop_thread = True
        if self.comm_thread is not None and self.comm_thread.is_alive() \
                and threading.current_thread() is not self.comm_thread:
            self.comm_thread.join(timeout=0.5)
        self._drop_conn("conn_rx")
        self._drop_conn("conn_tx")
        for name in ("serv_sock_recv", "serv_sock_send"):
            s = getattr(self, name, None)
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass


def main(args=None):
    rclpy.init(args=args)

    # SIGTERM (envoyé par ros2 launch à l'arrêt) traité comme Ctrl+C, pour
    # passer par le finally et fermer les sockets.
    def _sigterm(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _sigterm)

    node = None
    exit_code = 0
    try:
        node = PlcCommunication()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except OSError as e:
        # Port occupé (ou autre erreur socket) : message propre, sans traceback
        print(f"[plc_com] Impossible de démarrer le serveur PLC : {e}. "
              f"Vérifie qu'une autre instance n'utilise pas les ports "
              f"{PORT_recv}/{PORT_send}.")
        exit_code = 1
    finally:
        if node is not None:
            node.close_all()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    import sys
    sys.exit(main())
