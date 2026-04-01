#!/usr/bin/env python3
import math
import select
import socket
import struct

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


HOST = "127.0.0.1"  # Address IP du serveur
PORT = 8080  # Port du serveur

distance_entre_roues = 0.4  # m
rayon_roue = 0.05  # m
RAD_S_TO_RPM = 60 / (2 * math.pi)


class PlcCommunication(Node):
    """
    Subscribes to a cmd_vel topic publishing geometry_msgs/TwistStamped.
    """

    def __init__(self):
        super().__init__("cmd_vel_twiststamped_subscriber")

        # -------- Parameters -------- (Inchangé)
        self.declare_parameter("topic", "/cmd_vel_state_mach")
        self.declare_parameter("reliability", "reliable")
        self.declare_parameter("depth", 10)
        self.declare_parameter("log_throttle_sec", 0.2)
        self.declare_parameter("silent", False)

        topic = self.get_parameter("topic").get_parameter_value().string_value
        reliability_str = self.get_parameter("reliability").get_parameter_value().string_value
        depth = self.get_parameter("depth").get_parameter_value().integer_value
        self.log_throttle_sec = self.get_parameter("log_throttle_sec").get_parameter_value().double_value
        self.silent = self.get_parameter("silent").get_parameter_value().bool_value

        reliability = (
            ReliabilityPolicy.BEST_EFFORT
            if reliability_str.lower() in ("best_effort", "besteffort", "best-effort")
            else ReliabilityPolicy.RELIABLE
        )

        # -------- QoS -------- (Inchangé)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=int(depth),
            reliability=reliability,
            durability=DurabilityPolicy.VOLATILE,
        )

        # -------- Publishers --------- (Inchangé)
        self.pub_twist = self.create_publisher(TwistStamped, 'cmd_vel_fb', 10)
        self.pub_emergency = self.create_publisher(Bool, 'emergency_stop', 10)
        self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state_mach', 10)
        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state_mach', 10)

        # -------- Subscriber -------- (Inchangé)
        self.sub = self.create_subscription(TwistStamped, topic, self.twist_callback, qos)

        self.get_logger().info(
            f"Subscribed to {topic} (geometry_msgs/TwistStamped) | "
            f"QoS reliability={reliability_str}, depth={depth}"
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
        self.timer = self.create_timer(0.01, self.communication)

        self.get_logger().info("PlcCommunication node started as SERVER.")

    def mech_rpm_to_erpm(self, mech_rpm: float) -> int:
        """
        ERPM = mechanical_rpm * pole_pairs
        """
        # Assure-toi que POLE_PAIRS est défini (ex: self.pole_pairs ou une constante globale)
        erpm = int(round(mech_rpm * POLE_PAIRS))
        return max(-100_000, min(100_000, erpm))

    def twist_callback(self, msg: TwistStamped):
        # 1. Vérification de la connexion
        if self.conn is None:
            return

        # 2. EXTRACTION CORRECTE : accéder à .twist
        lin = msg.twist.linear
        ang = msg.twist.angular

        # --- La suite de tes calculs reste la même ---
        v_left_ms = lin.x - ang.z * distance_entre_roues / 2
        v_right_ms = lin.x + ang.z * distance_entre_roues / 2

        # rad/s -> RPM
        v_left_rpm = (v_left_ms / rayon_roue) * RAD_S_TO_RPM
        v_right_rpm = (v_right_ms / rayon_roue) * RAD_S_TO_RPM

        # Conversion en ERPM
        v_left_erpm = self.mech_rpm_to_erpm(v_left_rpm)
        v_right_erpm = self.mech_rpm_to_erpm(v_right_rpm)

        # 2. Préparation du payload (Attention au format ">ii" vs "<ii")
        # Ton simulateur utilise "=" ou "<" d'habitude, vérifie la cohérence !
        payload = struct.pack(">ii", int(v_left_erpm), int(v_right_erpm))

        try:
            # 3. Envoi via la connexion active du serveur
            self.conn.sendall(payload)
            
            # Log optionnel
            # self.get_logger().info(f"Commandes envoyées: L={v_left_erpm} R={v_right_erpm}")

        except Exception as e:
            self.get_logger().error(f"Erreur envoi vers automate: {e}")
            # Appel de la fonction de nettoyage pour réinitialiser le serveur
            if hasattr(self, 'cleanup_conn'):
                self.cleanup_conn()
            else:
                self.conn.close()
                self.conn = None


    def communication(self):
        # --- 1) Si personne n'est connecté, on essaie d'accepter un client ---
        if self.conn is None:
            try:
                readable, _, _ = select.select([self.serv_sock], [], [], 0.0)
                if readable:
                    self.conn, addr = self.serv_sock.accept()
                    self.conn.setblocking(False)
                    self.get_logger().info(f"Client connecté : {addr}")
                else:
                    return # Toujours personne
            except Exception as e:
                self.get_logger().error(f"Erreur accept : {e}")
                return

        # --- 2) Poll de la connexion active ---
        try:
            readable, _, exceptional = select.select([self.conn], [], [self.conn], 0.0)
        except (ValueError, OSError):
            self.cleanup_conn()
            return

        if exceptional:
            self.get_logger().error("Exception sur la connexion client")
            self.cleanup_conn()
            return
            
        if not readable:
            return

        # --- 3) Réception des données ---
        try:
            chunk = self.conn.recv(4096)
            if not chunk:
                self.get_logger().warn("Le client s'est déconnecté")
                self.cleanup_conn()
                return
            self.rx_buffer.extend(chunk)
        except (BlockingIOError, ConnectionResetError):
            return

        # --- 4) Analyse du buffer (MSG_SIZE = 40) ---
        MSG_SIZE = 40
        while len(self.rx_buffer) >= MSG_SIZE:
            msg = bytes(self.rx_buffer[:MSG_SIZE])
            del self.rx_buffer[:MSG_SIZE]

            # On garde ton unpack exact
            data = struct.unpack("=IiiihHIiiihH", msg)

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
            msg_l.can_id = int(data[0])
            msg_l.pos_deg = int(data[1])
            msg_l.pos_rad = int(data[2])
            msg_l.spd_erpm = int(data[3])
            msg_l.temp_c = int(data[4])
            msg_l.err = int(data[5])
            self.pub_left_motor.publish(msg_l)

            # Moteur Droit (Index 6 à 11)
            msg_r = MotorState()
            msg_r.stamp = self.get_clock().now().to_msg()
            msg_r.can_id = int(data[6])
            msg_r.pos_deg = int(data[7])
            msg_r.pos_rad = int(data[8])
            msg_r.spd_erpm = int(data[9])
            msg_r.temp_c = int(data[10])
            msg_r.err = int(data[11])
            self.pub_right_motor.publish(msg_r)
            
            # --- AJOUT POUR LE LOG ---
            #self.get_logger().info(
            #    f"PUBLISH Feedback -> Lin: {twist_msg.twist.linear.x:.2f} m/s, "
            #    f"Ang: {twist_msg.twist.angular.z:.2f} rad/s"
            #)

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
