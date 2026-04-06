#!/usr/bin/env python3
import math
import select
import socket
import struct
import threading

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from minos_interfaces.msg import MotorState

from minos_application.config.constants import (
    CAN_PACKET_SET_RPM,
    DISTANCE_ENTRE_ROUES,
    DRIVE_BASE_ID,
    DRIVE_LEFT_ID,
    DRIVE_RIGHT_ID,
    POLE_PAIRS,
    RAD_S_TO_RPM,
    RAYON_ROUE,
)


HOST = "192.168.0.2"  # Mets l'IP exacte de ton bridge br0
#HOST = "0.0.0.0"  # Mets l'IP exacte de ton bridge br0
PORT = 2000

distance_entre_roues = 0.4  # m
rayon_roue = 0.05  # m
RAD_S_TO_RPM = 60 / (2 * math.pi)


class PlcCommunication(Node):
    """
    Subscribes to a cmd_vel topic publishing geometry_msgs/TwistStamped.
    """

    def __init__(self):
        super().__init__("cmd_vel_twiststamped_subscriber")

        # QoS simple
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # -------- Publishers --------- (Inchangé)
        self.pub_twist = self.create_publisher(TwistStamped, 'cmd_vel_fb', 10)
        self.pub_emergency = self.create_publisher(Bool, 'emergency_stop', 10)
        self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state_mach', 10)
        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state_mach', 10)

        # -------- Subscriber -------- (Inchangé)
        #self.sub = self.create_subscription(Twist, "/cmd_vel", self.twist_callback, qos)
        self.sub = self.create_subscription(Twist, "/cmd_vel_state_mach", self.twist_callback, qos)

        self.get_logger().info(
            f"Subscribed to {"/cmd_vel"} (geometry_msgs/TwistStamped)"
        )

        # For throttled logging
        self._last_log_time = self.get_clock().now()

        # -------- CONFIGURATION SERVEUR TCP (Modifié) --------
        # 1. On crée la socket d'écoute
        self.serv_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        
        # 2. Option pour réutiliser le port immédiatement après un crash/arrêt
        self.serv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        
        # 3. On lie à l'adresse et on écoute
        self.serv_sock.bind((HOST, PORT))
        self.serv_sock.listen(1)
        
        # 4. Mode non-bloquant pour ne pas figer ROS
        self.serv_sock.setblocking(False)

        # 5. On initialise la variable de connexion à None
        self.conn = None 
        self.rx_buffer = bytearray()

        self.get_logger().info(f"Serveur PLC prêt sur {HOST}:{PORT}. En attente du simulateur...")

        # -------- Timer --------
        # On garde le timer à 0.01s (100Hz) pour la fonction communication
        #self.timer = self.create_timer(0.005, self.communication)

        # 1. On garde le serveur socket non-bloquant pour l'acceptation
        self.serv_sock.setblocking(False)
        self.conn = None
        self.rx_buffer = bytearray()

        # 2. AU LIEU DU TIMER : On lance un thread de lecture en arrière-plan
        self.stop_thread = False
        self.comm_thread = threading.Thread(target=self.tcp_receiver_loop, daemon=True)
        self.comm_thread.start()

        self.get_logger().info("Thread de réception PLC démarré.")

        #self.get_logger().info("PlcCommunication node started as SERVER.")

    def mech_rpm_to_erpm(self, mech_rpm: float) -> int:
        """
        ERPM = mechanical_rpm * pole_pairs
        """
        # Assure-toi que POLE_PAIRS est défini (ex: self.pole_pairs ou une constante globale)
        erpm = int(round(mech_rpm * POLE_PAIRS))
        return max(-100_000, min(100_000, erpm))

    def twist_callback(self, msg: Twist):
        # 1. Vérification de la connexion
        #if self.conn is None:
        #    return

        # 2. EXTRACTION CORRECTE : accéder à .twist
        lin = msg.linear 
        ang = msg.angular

        # --- La suite de tes calculs reste la même ---
        v_left_ms = lin.x - ang.z * distance_entre_roues / 2
        v_right_ms = lin.x + ang.z * distance_entre_roues / 2

        # rad/s -> RPM
        v_left_rpm = (v_left_ms / rayon_roue) * RAD_S_TO_RPM
        v_right_rpm = (v_right_ms / rayon_roue) * RAD_S_TO_RPM

        # Conversion en ERPM
        v_left_erpm = self.mech_rpm_to_erpm(v_left_rpm)
        v_right_erpm = self.mech_rpm_to_erpm(v_right_rpm)
        #v_left_erpm = 10
        #v_right_erpm = 5

        self.get_logger().info(f"Message envoye: {v_left_erpm}, {v_right_erpm}")

        # 2. Préparation du payload (Attention au format ">ii" vs "<ii")
        # Ton simulateur utilise "=" ou "<" d'habitude, vérifie la cohérence !
        payload = struct.pack(">ii", int(v_left_erpm), int(v_right_erpm))


        try:
            # 3. ENVOI RÉEL (Vérifie si la connexion existe)
            if self.conn:
                self.conn.sendall(payload)
                # Log limité pour ne pas ralentir le système
                # self.get_logger().info(f"Commandes envoyées: L={v_left_erpm} R={v_right_erpm}", throttle_duration_sec=0.1)
            else:
                self.get_logger().warn("Envoi impossible : PLC non connecté", throttle_duration_sec=2.0)

        except Exception as e:
            self.get_logger().error(f"Erreur envoi vers automate: {e}")
            self.conn = None
            
        """try:
            # 3. Envoi via la connexion active du serveur
            self.conn.sendall(payload)
            self.get_logger().error(f"EILEEEE")
            
            # Log optionnel
            # self.get_logger().info(f"Commandes envoyées: L={v_left_erpm} R={v_right_erpm}")

        except Exception as e:
            self.get_logger().error(f"Erreur envoi vers automate: {e}")
            # Appel de la fonction de nettoyage pour réinitialiser le serveur
            if hasattr(self, 'cleanup_conn'):
                self.cleanup_conn()
            else:
                self.conn.close()
                self.conn = None"""

    def tcp_receiver_loop(self):
        """Boucle tournant dans un thread séparé pour lire le TCP à haute fréquence."""
        MSG_SIZE = 40

        while rclpy.ok() and not self.stop_thread:
            # --- ÉTAPE A : Gérer la connexion si elle n'existe pas ---
            if self.conn is None:
                try:
                    # On attend une connexion (timeout court pour pouvoir quitter proprement)
                    readable, _, _ = select.select([self.serv_sock], [], [], 0.1)
                    if readable:
                        self.conn, addr = self.serv_sock.accept()
                        # IMPORTANT : Ici on met la connexion en mode BLOQUANT pour le thread
                        self.conn.setblocking(True) 
                        self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        self.get_logger().info(f"--- PLC CONNECTÉ (Thread) : {addr} ---")
                except Exception as e:
                    continue
                continue

            # --- ÉTAPE B : Lecture bloquante (Réactivité maximale) ---
            try:
                # Le thread va "freezer" ici jusqu'à ce que le PLC envoie un paquet
                # C'est BEAUCOUP plus rapide qu'un timer
                chunk = self.conn.recv(4096) 
                
                if not chunk:
                    self.get_logger().warn("Le PLC s'est déconnecté.")
                    self.conn.close()
                    self.conn = None
                    continue

                self.rx_buffer.extend(chunk)

                # --- ÉTAPE C : Traitement des paquets complets ---
                while len(self.rx_buffer) >= MSG_SIZE:
                    msg = bytes(self.rx_buffer[:MSG_SIZE])
                    del self.rx_buffer[:MSG_SIZE]
                    
                    # On appelle la fonction de décodage (à isoler si possible)
                    self.process_plc_data(msg)

            except Exception as e:
                self.get_logger().error(f"Erreur thread lecture : {e}")
                if self.conn: self.conn.close()
                self.conn = None
    
    def process_plc_data(self, msg):
        """Décodage et publication des données du PLC (Thread-safe)"""
        try:
            # 1. Décodage des 40 octets
            # Format: > (Big Endian), I (Unsigned Int), i (Int), h (Short), H (Unsigned Short)
            data = struct.unpack(">IiiihHIiiihH", msg)
            
            # Extraction des données clés
            spd_left = data[3]
            emergency_left = data[5]
            spd_right = data[9]
            emergency_right = data[11]

            # 2. Publication de l'état d'urgence
            msg_stop = Bool()
            msg_stop.data = (emergency_left == 1 or emergency_right == 1)
            self.pub_emergency.publish(msg_stop)

            if msg_stop.data:
                # On log l'erreur max 1 fois par seconde pour ne pas saturer l'IPC
                self.get_logger().error("ARRÊT D'URGENCE ACTIF !", throttle_duration_sec=1.0)

            # 3. Publication de la vitesse (Rétroaction Twist)
            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = "base_link"

            # Conversion RPM -> m/s (Assure-toi que spd_left est bien en RPM)
            v_l = (spd_left / RAD_S_TO_RPM) * rayon_roue
            v_r = (spd_right / RAD_S_TO_RPM) * rayon_roue

            twist_msg.twist.linear.x = (v_l + v_r) / 2.0
            twist_msg.twist.angular.z = (v_r - v_l) / distance_entre_roues

            self.pub_twist.publish(twist_msg)

            # 4. Détails Moteur Gauche (Index 0 à 5)
            msg_l = MotorState()
            msg_l.stamp = self.get_clock().now().to_msg()
            msg_l.can_id = data[0]
            msg_l.pos_deg = data[1]
            msg_l.pos_rad = data[2]
            msg_l.spd_erpm = data[3]
            msg_l.temp_c = data[4]
            msg_l.err = data[5]
            self.pub_left_motor.publish(msg_l)

            # 5. Détails Moteur Droit (Index 6 à 11)
            msg_r = MotorState()
            msg_r.stamp = self.get_clock().now().to_msg()
            msg_r.can_id = data[6]
            msg_r.pos_deg = data[7]
            msg_r.pos_rad = data[8]
            msg_r.spd_erpm = data[9]
            msg_r.temp_c = data[10]
            msg_r.err = data[11]
            self.pub_right_motor.publish(msg_r)

            
            self.get_logger().info(f"Message recu droit: {msg_r.can_id}, {msg_r.pos_deg}, {msg_r.pos_rad}, {msg_r.spd_erpm}, {msg_r.temp_c}, {msg_r.err}")
            self.get_logger().info(f"Message recu gauche: {msg_l.can_id}, {msg_l.pos_deg}, {msg_l.pos_rad}, {msg_l.spd_erpm}, {msg_l.temp_c}, {msg_l.err}")
            
            
        except Exception as e:
            self.get_logger().error(f"Erreur lors du traitement des données PLC : {e}")



    """def communication(self):
        # --- 1) Garde ce bloc pour accepter la connexion ---
        if self.conn is None:
            try:
                readable, _, _ = select.select([self.serv_sock], [], [], 0.0)
                if readable:
                    self.conn, addr = self.serv_sock.accept()
                    self.conn.setblocking(False)

                    # --- AJOUTE LA LIGNE ICI ---
                    self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

                    self.get_logger().info(f"--- PLC CONNECTÉ : {addr} ---")
                return 
            except Exception as e:
                self.get_logger().error(f"Erreur accept : {e}")
                return

        # --- 2) REMPLACE LE RESTE (le select de lecture) PAR CECI ---
        try:
            # On essaie de lire tout ce qui arrive (jusqu'à 1024 octets)
            chunk = self.conn.recv(1024) # On lit tout ce qui est dispo
            
            if chunk:
                # SI ON REÇOIT QUELQUE CHOSE, ON LE LOGGE EN HEXADÉCIMAL
                #self.get_logger().info(f"DONNÉES REÇUES ({len(chunk)} octets) : {chunk.hex()}")
                self.rx_buffer.extend(chunk)
            else:
                # Si chunk est vide, le PLC a fermé la connexion
                self.get_logger().warn("Le PLC s'est déconnecté.")
                self.conn.close()
                self.conn = None
                return

        except BlockingIOError:
            # C'est normal : aucune donnée n'est arrivée à cet instant précis
            #self.get_logger().error(f"Rien")
            pass
        except Exception as e:
            self.get_logger().error(f"Erreur lecture : {e}")
            self.conn = None
            return

        # 3. SYNCHRONISATION (La boucle while arrive ici)
        MSG_SIZE = 40

        # Tant qu'on a au moins 40 octets (ou 80, ou 120...)
        while len(self.rx_buffer) >= MSG_SIZE:
            # On extrait les 40 premiers
            msg = bytes(self.rx_buffer[:MSG_SIZE])
            
            # ON LES SUPPRIME DU BUFFER (C'est ça qui synchronise !)
            del self.rx_buffer[:MSG_SIZE]
            #self.get_logger().info(f"Paquet brut reçu : {msg.hex()}")

            # 4. DÉCODAGE ET PUBLICATION
            #try:
            # Décodage des 40 octets extraits
            data = struct.unpack(">IiiihHIiiihH", msg)

            spd_left = data[3]
            emergency_left = data[5]
            spd_right = data[9]
            emergency_right = data[11]

            # --- PUBLICATION DE L'ÉTAT D'URGENCE ---
            msg_stop = Bool()
            #msg_stop.data = True if emergency_left == 1 else False
            msg_stop.data = (emergency_left == 1 or emergency_right == 1)
            self.pub_emergency.publish(msg_stop)

            if msg_stop.data:
                self.get_logger().error("ARRÊT D'URGENCE ACTIF !")

            # --- PUBLICATION DE LA VITESSE (RÉTROACTION) ---
            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = "base_link"

            # Conversion RPM -> m/s
            v_l = (spd_left / RAD_S_TO_RPM) * rayon_roue
            v_r = (spd_right / RAD_S_TO_RPM) * rayon_roue

            twist_msg.twist.linear.x = (v_l + v_r) / 2.0
            twist_msg.twist.angular.z = (v_r - v_l) / distance_entre_roues

            self.pub_twist.publish(twist_msg)

            # Moteur Gauche (Index 0 à 5)
            msg_l = MotorState()
            msg_l.stamp = self.get_clock().now().to_msg()
            msg_l.can_id = data[0]
            msg_l.pos_deg = data[1]
            msg_l.pos_rad = data[2]
            msg_l.spd_erpm = data[3]
            msg_l.temp_c = data[4]
            msg_l.err = data[5]
            self.pub_left_motor.publish(msg_l)

            # Moteur Droit (Index 6 à 11)
            msg_r = MotorState()
            msg_r.stamp = self.get_clock().now().to_msg()
            msg_r.can_id = data[6]
            msg_r.pos_deg = data[7]
            msg_r.pos_rad = data[8]
            msg_r.spd_erpm = data[9]
            msg_r.temp_c = data[10]
            msg_r.err = data[11]
            self.pub_right_motor.publish(msg_r)


            self.get_logger().info(f"Message recu droit: {msg_r.can_id}, {msg_r.pos_deg}, {msg_r.pos_rad}, {msg_r.spd_erpm}, {msg_r.temp_c}, {msg_r.err}")
            self.get_logger().info(f"Message recu gauche: {msg_l.can_id}, {msg_l.pos_deg}, {msg_l.pos_rad}, {msg_l.spd_erpm}, {msg_l.temp_c}, {msg_l.err}")
            
            # --- AJOUT POUR LE LOG ---
            #self.get_logger().info(
            #    f"PUBLISH Feedback -> Lin: {twist_msg.twist.linear.x:.2f} m/s, "
            #    f"Ang: {twist_msg.twist.angular.z:.2f} rad/s"
            #)

            #except Exception as e:
            #    self.get_logger().error(f"Erreur unpack : {e}")
            #    self.rx_buffer.clear() # On vide tout en cas d'erreur de format
            #    break"""

    def cleanup_conn(self):
        """Ferme la connexion client sans couper le serveur."""
        if self.conn:
            self.conn.close()
        self.conn = None
        self.rx_buffer = bytearray()
        self.get_logger().info("Prêt à recevoir une nouvelle connexion.")


def main(args=None):
    rclpy.init(args=args)
    node = PlcCommunication()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
