#!/usr/bin/env python3
import math
import select
import socket
import struct

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

HOST = "192.168.1.10"  # Address IP du serveur
PORT = 4840  # Port du serveur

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
        self.declare_parameter("topic", "/cmd_vel")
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

        # -------- Subscriber --------
        self.sub = self.create_subscription(
            TwistStamped, topic, self.twist_callback, qos
        )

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

        self.get_logger().info(
            f"[{stamp.sec}.{stamp.nanosec:09d}] frame='{frame}' "
            f"lin(x,y,z)=({lin.x:.3f}, {lin.y:.3f}, {lin.z:.3f}) "
            f"ang(x,y,z)=({ang.x:.3f}, {ang.y:.3f}, {ang.z:.3f})"
        )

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

    def send_and_receive(self, sock, v_left: float, v_right: float) -> None:
        payload = struct.pack("<ff", v_left, v_right)
        sock.sendall(payload)

    def communication(self):
        # A VERIFIER

        # 1) poll non-blocking
        readable, _, exceptional = select.select([self.sock], [], [self.sock], 0.0)
        if exceptional:
            self.get_logger().error("Socket exception")
            return
        if not readable:
            return

        # 2) recv
        try:
            chunk = self.sock.recv(4096)
            if not chunk:
                self.get_logger().warn("Server disconnected")
                self.sock.close()
                return
            self.rx_buffer.extend(chunk)
        except BlockingIOError:
            return

        # 3) parse fixed 8-byte messages (<ff)
        MSG_SIZE = 8
        while len(self.rx_buffer) >= MSG_SIZE:
            msg = bytes(self.rx_buffer[:MSG_SIZE])
            del self.rx_buffer[:MSG_SIZE]

            left, right = struct.unpack("<ff", msg)
            self.get_logger().info(f"RX left={left:.2f} right={right:.2f}")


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
