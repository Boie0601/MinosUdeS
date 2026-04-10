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


HOST_recv = "192.168.0.2"  # Mets l'IP exacte de ton bridge br0
#HOST = "0.0.0.0"  # Mets l'IP exacte de ton bridge br0
PORT_recv = 2005

HOST_send = "192.168.0.2"  # Mets l'IP exacte de ton bridge br0
#HOST = "0.0.0.0"  # Mets l'IP exacte de ton bridge br0
PORT_send = 2000

distance_entre_roues = 0.4  # m
rayon_roue = 0.05  # m
RAD_S_TO_RPM = 60 / (2 * math.pi)


class PlcCommunication(Node):
    """
    Subscribes to a cmd_vel topic publishing geometry_msgs/TwistStamped.
    """

    def __init__(self):
        super().__init__("cmd_vel_twiststamped_subscriber")

        # 1. État de la connexion et synchronisation
        # Dans le __init__
        self.conn_rx = None  # Client connecté sur 2000
        self.conn_tx = None  # Client connecté sur 2005 (C'est lui qu'on veut)
        self.lock = threading.Lock()
        self.rx_buffer = bytearray()
        self.stop_thread = False

        # 2. QoS et Publishers / Subscribers
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.pub_twist = self.create_publisher(TwistStamped, 'cmd_vel_fb', 10)
        self.pub_emergency = self.create_publisher(Bool, 'emergency_stop', 10)
        self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state', 10)
        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state', 10)

        self.sub = self.create_subscription(Twist, "/cmd_vel_state_mach", self.twist_callback, qos)

        # 3. Configuration Serveur TCP réception PLC
        self.serv_sock_recv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.serv_sock_recv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.serv_sock_recv.bind((HOST_recv, PORT_recv))
        self.serv_sock_recv.listen(1)
        
        # On le met en non-bloquant pour que le thread puisse faire un select() 
        # sans rester figé si personne ne se connecte
        self.serv_sock_recv.setblocking(False)

        # 3. Configuration Serveur TCP envoie PLC
        self.serv_sock_send = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.serv_sock_send.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.serv_sock_send.bind((HOST_send, PORT_send))
        self.serv_sock_send.listen(1)
        
        # On le met en non-bloquant pour que le thread puisse faire un select() 
        # sans rester figé si personne ne se connecte
        self.serv_sock_send.setblocking(False)

        # 4. Lancement du Thread (Remplace le timer)
        self.comm_thread = threading.Thread(target=self.tcp_receiver_loop, daemon=True)
        self.comm_thread.start()

        self.get_logger().info(f"Serveur PLC prêt sur {HOST_recv}:{PORT_recv}. Thread de réception lancé.")
        self.get_logger().info(f"Serveur PLC prêt sur {HOST_send}:{PORT_send}. Thread d'envoi lancé.")

        """# Variable pour stocker la dernière commande reçue de ROS
        self.last_payload = struct.pack(">ii", 0, 0) 

        # Création d'un timer pour envoyer au PLC à une fréquence fixe (ex: 20Hz = 0.05s)
        self.send_freq = 0.05  # 20 Hz
        self.send_timer = self.create_timer(self.send_freq, self.send_to_plc)

        self.get_logger().info(f"Envoi au PLC configuré à {1/self.send_freq} Hz")"""


    def mech_rpm_to_erpm(self, mech_rpm: float) -> int:
        """
        ERPM = mechanical_rpm * pole_pairs
        """
        # Assure-toi que POLE_PAIRS est défini (ex: self.pole_pairs ou une constante globale)
        erpm = int(round(mech_rpm * POLE_PAIRS))
        return max(-100_000, min(100_000, erpm))

    def twist_callback(self, msg: Twist):
        """ Envoie des données au PLC dès qu'un message ROS arrive """
        connection = self.conn_tx
        if connection is None:
            return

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
            #with self.lock: # On sécurise l'accès à la socket
            connection.sendall(payload)
            # Ou pour re-décoder et vérifier les valeurs
            verif = struct.unpack(">ii", payload)
            self.get_logger().info(f"Valeurs re-décodées: L={verif[0]}, R={verif[1]}")
        except Exception as e:
            self.get_logger().error(f"Erreur envoi PLC : {e}")
            self.conn_tx = None # La boucle de réception gérera la reconnexion

    def tcp_receiver_loop(self):
        MSG_SIZE = 40

        while rclpy.ok() and not self.stop_thread:
            # --- 1. GESTION DES CONNEXIONS (Accept) ---
            # On vérifie si l'un des deux serveurs a un client qui attend
            try:
                # On surveille les deux serveurs en même temps
                readable, _, _ = select.select([self.serv_sock_recv, self.serv_sock_send], [], [], 0.05)
                
                for sock in readable:
                    if sock is self.serv_sock_recv and self.conn_rx is None:
                        # Client se connecte sur 2000 (RÉCEPTION)
                        new_conn, addr = self.serv_sock_recv.accept()
                        new_conn.settimeout(0.01)
                        with self.lock:
                            self.conn_rx = new_conn
                        self.get_logger().info(f"--- PLC CONNECTÉ RÉCEPTION (2000) : {addr} ---")
                    
                    elif sock is self.serv_sock_send and self.conn_tx is None:
                        # Client se connecte sur 2005 (ENVOI)
                        new_conn, addr = self.serv_sock_send.accept()
                        # Pas besoin de timeout court ici, on ne fait que du sendall
                        with self.lock:
                            self.conn_tx = new_conn
                        self.get_logger().info(f"--- PLC CONNECTÉ ENVOI (2005) : {addr} ---")
            except Exception as e:
                self.get_logger().error(f"Erreur select/accept : {e}")

            # --- 2. LECTURE DES DONNÉES (Port 2000 uniquement) ---
            if self.conn_rx:
                try:
                    chunk = self.conn_rx.recv(4096) 
                    if not chunk:
                        self.get_logger().warn("Le PLC (Réception) s'est déconnecté.")
                        with self.lock:
                            self.conn_rx.close()
                            self.conn_rx = None
                    else:
                        self.rx_buffer.extend(chunk)
                        while len(self.rx_buffer) >= MSG_SIZE:
                            msg = bytes(self.rx_buffer[:MSG_SIZE])
                            del self.rx_buffer[:MSG_SIZE]
                            self.process_plc_data(msg)
                except socket.timeout:
                    pass
                except Exception as e:
                    self.get_logger().error(f"Erreur lecture port 2000 : {e}")
                    with self.lock:
                        self.conn_rx = None

    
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


    def cleanup_conn(self):
        """Ferme la connexion client sans couper le serveur."""
        if self.conn_rx:
            self.conn_rx.close()
        self.conn_rx = None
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
        if node.conn_rx:
            try:
                # Dis au PLC qu'on ferme la transmission
                node.conn_rx.shutdown(socket.SHUT_RDWR)
                node.conn_rx.close()
            except:
                pass
        if node.conn_tx:
            try:
                # Dis au PLC qu'on ferme la transmission
                node.conn_tx.shutdown(socket.SHUT_RDWR)
                node.conn_tx.close()
            except:
                pass
        node.serv_sock_recv.close()
        node.stop_thread = True
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
