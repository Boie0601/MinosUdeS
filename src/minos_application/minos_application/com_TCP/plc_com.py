#!/usr/bin/env python3
import math
import select
import socket
import struct

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from minos_interfaces.msg import MotorState


HOST = "127.0.0.1"  # Address IP du serveur
PORT = 65432  # Port du serveur

distance_entre_roues = 0.4  # m
rayon_roue = 0.05  # m
RAD_S_TO_RPM = 60 / (2 * math.pi)


class PlcCommunication(Node):
    """
    Subscribes to a cmd_vel topic publishing geometry_msgs/TwistStamped.
    """

    def __init__(self):
        super().__init__("cmd_vel_twiststamped_subscriber")

        # -------- Parameters --------
        self.declare_parameter("topic", "/cmd_vel_state_mach")
        self.declare_parameter("reliability", "reliable")  # or "best_effort"
        self.declare_parameter("depth", 10)
        self.declare_parameter("log_throttle_sec", 0.2)  # log at most every N seconds
        self.declare_parameter("silent", False)

        topic = self.get_parameter("topic").get_parameter_value().string_value
        reliability_str = (
            self.get_parameter("reliability").get_parameter_value().string_value
        )
        depth = self.get_parameter("depth").get_parameter_value().integer_value
        self.log_throttle_sec = (
            self.get_parameter("log_throttle_sec").get_parameter_value().double_value
        )
        self.silent = self.get_parameter("silent").get_parameter_value().bool_value

        reliability = (
            ReliabilityPolicy.BEST_EFFORT
            if reliability_str.lower() in ("best_effort", "besteffort", "best-effort")
            else ReliabilityPolicy.RELIABLE
        )

        # -------- QoS --------
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=int(depth),
            reliability=reliability,
            durability=DurabilityPolicy.VOLATILE,
        )

        # -------- Publisher ---------
        self.pub_twist = self.create_publisher(TwistStamped, 'cmd_vel_fb', 10)
        self.pub_emergency = self.create_publisher(Bool, 'emergency_stop', 10)
        self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state_mach', 10)
        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state_mach', 10)

        # -------- Subscriber --------
        self.sub = self.create_subscription(
            TwistStamped, topic, self.twist_callback, qos
        )
        """# Dans le __init__, remplace les ~20 lignes de paramètres par :
        topic = 'cmd_vel'
        self.sub = self.create_subscription(
            TwistStamped, 
            'cmd_vel', 
            self.twist_callback, 
            10) # 10 est la profondeur de la file d'attente (depth)"""


        self.get_logger().info(
            f"Subscribed to {topic} (geometry_msgs/TwistStamped) | "
            f"QoS reliability={reliability_str}, depth={depth}"
        )

        # For throttled logging
        self._last_log_time = self.get_clock().now()

        # Client connected to PLC
        # Connection
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((HOST, PORT))
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.setblocking(False)

        self.rx_buffer = bytearray()

        self.get_logger().info("Connected to server.")

        # Send of data
        # Meme frequence que le serveur publie
        self.timer = self.create_timer(0.01, self.communication)

        self.get_logger().info("PlcCommunication node started.")

    def twist_callback(self, msg: TwistStamped):
        # If you want to consume the values (e.g., drive robot), do it here.
        lin = msg.twist.linear
        ang = msg.twist.angular

        #  TEST
        stamp = msg.header.stamp
        frame = msg.header.frame_id

        #self.get_logger().info(
        #    f"[{stamp.sec}.{stamp.nanosec:09d}] frame='{frame}' "
        #    f"lin(x,y,z)=({lin.x:.3f}, {lin.y:.3f}, {lin.z:.3f}) "
        #    f"ang(x,y,z)=({ang.x:.3f}, {ang.y:.3f}, {ang.z:.3f})"
        #)

        # Speed of each wheel
        # m/s
        v_left_ms = lin.x - ang.z * distance_entre_roues / 2
        v_right_ms = lin.x + ang.z * distance_entre_roues / 2

        # rad/s
        v_left_rads = v_left_ms / rayon_roue
        v_right_rads = v_right_ms / rayon_roue

        # RPM
        v_left_rpm = v_left_rads * RAD_S_TO_RPM
        v_right_rpm = v_right_rads * RAD_S_TO_RPM
        self.send_and_receive(self.sock, v_left_rpm, v_right_rpm)

        self.get_logger().info(
            f"Envoie vers plc = Roue G=({v_left_rpm}) Roue D=({v_right_rpm})"
        )

    def send_and_receive(self, sock, v_left: float, v_right: float) -> None:
        payload = struct.pack("<ff", v_left, v_right)
        sock.sendall(payload)

    def communication(self):
         # 1) Vérifie si la socket est déjà fermée
        if self.sock is None or self.sock.fileno() == -1:
            return
        
        # 2) poll non-blocking
        try:
            readable, _, exceptional = select.select([self.sock], [], [self.sock], 0.0)
        except (ValueError, OSError):
            return
        
        if exceptional:
            self.get_logger().error("Exception sur la socket")
            self.cleanup_socket()
            return
            
        if not readable:
            return

        # 3) recv
        try:
            chunk = self.sock.recv(4096)
            if not chunk:
                self.get_logger().warn("Serveur déconnecté")
                self.cleanup_socket()
                return
            self.rx_buffer.extend(chunk)
        except (BlockingIOError, ConnectionResetError):
            return

        # 3) parse 12-byte messages (<fff) -> left, right, emergency
        MSG_SIZE = 46 
        while len(self.rx_buffer) >= MSG_SIZE:
            msg = bytes(self.rx_buffer[:MSG_SIZE])
            del self.rx_buffer[:MSG_SIZE]

            data = struct.unpack("=IffffhBIffffhB", msg)

            spd_left = data[3]
            emergency_left = data[6]
            spd_right = data[10]
            emergency_right = data[13]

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

           # --- Publication MotorState (Exemple pour le moteur gauche) ---
            msg_left = MotorState()
            msg_left.stamp = self.get_clock().now().to_msg()
            msg_left.can_id = int(data[0])
            msg_left.pos_deg = float(data[1])
            msg_left.pos_rad = float(data[2])
            msg_left.spd_erpm = float(data[3])
            msg_left.cur_a = float(data[4])
            msg_left.temp_c = int(data[5])
            self.pub_left_motor.publish(msg_left)

            # --- Publication MotorState (Exemple pour le moteur droite) ---
            msg_right = MotorState()
            msg_right.stamp = self.get_clock().now().to_msg()
            msg_right.can_id = int(data[0])
            msg_right.pos_deg = float(data[1])
            msg_right.pos_rad = float(data[2])
            msg_right.spd_erpm = float(data[3])
            msg_right.cur_a = float(data[4])
            msg_right.temp_c = int(data[5])
            self.pub_right_motor.publish(msg_right)
            
            # --- AJOUT POUR LE LOG ---
            #self.get_logger().info(
            #    f"PUBLISH Feedback -> Lin: {twist_msg.twist.linear.x:.2f} m/s, "
            #    f"Ang: {twist_msg.twist.angular.z:.2f} rad/s"
            #)

    def cleanup_socket(self):
        """Ferme proprement la socket et arrête le timer pour éviter le crash."""
        if self.sock:
            self.sock.close()
        if hasattr(self, 'timer'):
            self.timer.cancel() # Arrête le timer ROS 2
        self.get_logger().info("Socket nettoyée et timer arrêté.")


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
