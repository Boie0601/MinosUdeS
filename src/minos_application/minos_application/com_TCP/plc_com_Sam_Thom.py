#!/usr/bin/env python3
import math
import select
import socket
import struct
from typing import Optional, TypedDict

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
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

HOST = "0.0.0.0"  # IMPORTANT : écouter toutes les interfaces
PORT = 2000

distance_entre_roues = 0.4
rayon_roue = 0.05
RAD_S_TO_RPM = 60 / (2 * math.pi)


class MotorStateData(TypedDict):
    pos_deg: float
    pos_rad: float
    spd_erpm: float
    cur_a: float
    temp_c: int
    err: int
    stamp: Time


def mech_rpm_to_erpm(mech_rpm: float) -> int:
    """
    ERPM = mechanical_rpm * pole_pairs
    Returns an int ERPM suitable for the driver (clamped to [-100000, 100000]).
    """
    erpm = int(round(mech_rpm * POLE_PAIRS))
    return max(-100_000, min(100_000, erpm))


class PlcCommunication(Node):
    def __init__(self):
        super().__init__("plc_server")

        # QoS simple
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # -------- Publisher ---------
        self.pub_twist = self.create_publisher(TwistStamped, 'cmd_vel_fb', 10)
        self.pub_emergency = self.create_publisher(Bool, 'emergency_stop', 10)
        self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state_mach', 10)
        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state_mach', 10)

        self.sub = self.create_subscription(Twist, "/cmd_vel", self.twist_callback, qos)

        # -------- SERVER SOCKET --------
        self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_sock.bind((HOST, PORT))
        self.server_sock.listen(1)
        self.server_sock.setblocking(False)

        self.client_sock = None
        self.rx_buffer = bytearray()

        self.get_logger().info(f"Serveur en écoute sur {HOST}:{PORT}")

        # Timer 100 Hz
        self.timer = self.create_timer(0.01, self.communication)

    def twist_callback(self, msg: Twist):
        if self.client_sock is None:
            return

        lin = msg.linear
        ang = msg.angular

        v_left_ms = lin.x - ang.z * DISTANCE_ENTRE_ROUES / 2
        v_right_ms = lin.x + ang.z * DISTANCE_ENTRE_ROUES / 2

        # rad/s
        v_left_rads = v_left_ms / RAYON_ROUE
        v_right_rads = v_right_ms / RAYON_ROUE

        # RPM
        v_left_rpm = v_left_rads * RAD_S_TO_RPM
        v_right_rpm = v_right_rads * RAD_S_TO_RPM

        v_left_erpm = mech_rpm_to_erpm(mech_rpm=v_left_rpm)
        v_right_erpm = mech_rpm_to_erpm(mech_rpm=v_right_rpm)

        payload = struct.pack(">ii", int(v_left_erpm), int(v_right_erpm))

        try:
            self.client_sock.sendall(payload)
            self.get_logger().info(
                f"v_left_rpm {v_left_erpm}, v_right_rpm {v_right_erpm}"
            )

        except Exception as e:
            self.get_logger().error(f"Erreur envoi: {e}")
            self.client_sock.close()
            self.client_sock = None

    def communication(self):
        # 1️⃣ accepter une connexion si aucune
        if self.client_sock is None:
            try:
                client, addr = self.server_sock.accept()
                client.setblocking(False)
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

                self.client_sock = client
                self.get_logger().info(f"PLC connecté depuis {addr}")
            except BlockingIOError:
                return

        # 2️⃣ réception non bloquante
        try:
            chunk = self.client_sock.recv(4096)
            if not chunk:
                self.get_logger().warn("PLC déconnecté")
                self.client_sock.close()
                self.client_sock = None
                return

            self.rx_buffer.extend(chunk)

        except BlockingIOError:
            return
        except Exception as e:
            self.get_logger().error(f"Erreur réception: {e}")
            self.client_sock.close()
            self.client_sock = None
            return

        # 3️⃣ parsing (3 floats)
        MSG_SIZE = 12
        while len(self.rx_buffer) >= MSG_SIZE:
            msg = bytes(self.rx_buffer[:MSG_SIZE])
            del self.rx_buffer[:MSG_SIZE]

            left_rpm, right_rpm, emergency_val = struct.unpack("<fff", msg)

            # Emergency
            msg_stop = Bool()
            msg_stop.data = emergency_val == 1
            self.pub_emergency.publish(msg_stop)

            if msg_stop.data:
                self.get_logger().error("ARRÊT D'URGENCE ACTIF !")

            # Feedback vitesse
            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = "base_link"

            v_l = (left_rpm / RAD_S_TO_RPM) * rayon_roue
            v_r = (right_rpm / RAD_S_TO_RPM) * rayon_roue

            twist_msg.twist.linear.x = (v_l + v_r) / 2.0
            twist_msg.twist.angular.z = (v_r - v_l) / distance_entre_roues

            self.pub_twist.publish(twist_msg)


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
