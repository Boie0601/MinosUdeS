#!/usr/bin/env python3
import math
import struct

import can
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

distance_entre_roues = 0.4  # m
rayon_roue = 0.05  # m
RAD_S_TO_RPM = 60 / (2 * math.pi)

DRIVE_RIGHT_ID = 1
DRIVE_LEFT_ID = 2


CHANNEL = "can0"  # adapt to your interface, e.g., "pcan", "socketcan", "ixxat"
BITRATE = 1_000_000  # AK driver default
# NODE_ID = 1  # your motor's CAN ID
CAN_PACKET_SET_RPM = 3  # speed mode selector from the manual


def mech_rpm_to_erpm(mech_rpm: float, pole_pairs: int) -> int:
    """
    ERPM = mechanical_rpm * pole_pairs
    Returns an int ERPM suitable for the driver (clamped to [-100000, 100000]).
    """
    erpm = int(round(mech_rpm * pole_pairs))
    return max(-100_000, min(100_000, erpm))


class CmdVelTwistStampedSubscriber(Node):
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
        self.sub = self.create_subscription(TwistStamped, topic, self._callback, qos)

        self.get_logger().info(
            f"Subscribed to {topic} (geometry_msgs/TwistStamped) | "
            f"QoS reliability={reliability_str}, depth={depth}"
        )

        self.v_left_erpm = 0
        self.v_right_erpm = 0

        try:
            self.bus = can.Bus(interface="socketcan", channel="can0")
            # So when i pug in the pcan devise i run this: sudo ip link set can0 up type can bitrate 500000 and then change my code to bus = can.Bus(interface="socketcan", channel="can0")
            # self.bus = can.interface.Bus(
            #     bustype="pcan", channel="PCAN_USBBUS1", bitrate=500000
            # )
            print("CAN bus initialized successfully")
        except can.CanError as e:
            print(f"CAN bus initialization failed: {e}")

        self.timer = self.create_timer(0.02, self.send_can_message)

        # Meme frequence que le serveur publie
        self.timer = self.create_timer(0.01, self.read_can_message)

    def _callback(self, msg: TwistStamped):
        # If you want to consume the values (e.g., drive robot), do it here.
        lin = msg.twist.linear
        ang = msg.twist.angular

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

        self.v_left_erpm = mech_rpm_to_erpm(mech_rpm=v_left_rpm, pole_pairs=14)
        self.v_right_erpm = mech_rpm_to_erpm(mech_rpm=v_right_rpm, pole_pairs=14)

        # v_left_rpm_int32 = int(np.int32(v_left_rpm))
        # v_right_rpm_int32 = int(np.int32(v_right_rpm))

        # Send CAN messages
        # self.send_can_message(v_left_erpm, DRIVE_LEFT_ID)
        # self.send_can_message(v_right_rpm, drive_right_id) # mettre le bus aussi i guess

    def send_can_message(self):
        if self.bus is None:
            return  # or log once / throttle an error

        # Right wheel
        arb_id_right = (CAN_PACKET_SET_RPM << 8) | (DRIVE_RIGHT_ID & 0xFF)
        data_right = struct.pack(">i", int(self.v_right_erpm))  # big-endian int32
        msg_right = can.Message(
            arbitration_id=arb_id_right, is_extended_id=True, data=data_right
        )

        # Left wheel
        arb_id_left = (CAN_PACKET_SET_RPM << 8) | (DRIVE_LEFT_ID & 0xFF)
        data_left = struct.pack(">i", int(self.v_left_erpm))  # big-endian int32
        msg_left = can.Message(
            arbitration_id=arb_id_left, is_extended_id=True, data=data_left
        )

        try:
            self.bus.send(msg_left)
            # print(f"Message erpm sent on {DRIVE_LEFT_ID} with erpm {self.v_left_erpm}")
        except can.CanError as e:
            print(f"Message send failed: {e}")

        # try:
        #     self.bus.send(msg_right)
        #     print(f"Message erpm sent on {DRIVE_RIGHT_ID} with erpm {self.v_right_erpm}")
        # except can.CanError as e:
        #     print(f"Message send failed: {e}")

    def read_can_message(self):
        if self.bus is None:
            return

        # Short timeout to avoid blocking ROS executor
        message = self.bus.recv(timeout=0.0)  # non-blocking poll
        if message is None:
            return
            # self.get_logger().info(f"Received CAN: {message}")

        data = message.data
        # Position = int16 from Data[0..1], big-endian, scaled by 0.1 degree
        pos_raw = int.from_bytes(data[0:2], byteorder="big", signed=True)
        pos_deg = (
            pos_raw * 0.1
        )  # degrees [1](https://usherbrooke-my.sharepoint.com/personal/lams0701_usherbrooke_ca/Documents/Fichiers%20de%20conversation%20Microsoft%20Copilot/CUBEMARS-CAN-CONFIG.pdf)
        pos_rad = math.radians(pos_deg)

        # Optional: also decode other fields from the same frame
        if len(data) >= 8:
            spd_raw = int.from_bytes(data[2:4], byteorder="big", signed=True)
            cur_raw = int.from_bytes(data[4:6], byteorder="big", signed=True)
            temp_c = int.from_bytes(data[6:7], byteorder="big", signed=True)
            err = data[7]

            spd_erpm = (
                spd_raw * 10.0
            )  # electrical RPM [1](https://usherbrooke-my.sharepoint.com/personal/lams0701_usherbrooke_ca/Documents/Fichiers%20de%20conversation%20Microsoft%20Copilot/CUBEMARS-CAN-CONFIG.pdf)
            cur_a = (
                cur_raw * 0.01
            )  # amps [1](https://usherbrooke-my.sharepoint.com/personal/lams0701_usherbrooke_ca/Documents/Fichiers%20de%20conversation%20Microsoft%20Copilot/CUBEMARS-CAN-CONFIG.pdf)

            self.get_logger().info(
                f"CAN 0x{message.arbitration_id:X} pos={pos_deg:.1f}° ({pos_rad:.3f} rad) "
                f"spd={spd_erpm:.1f} eRPM cur={cur_a:.2f} A temp={temp_c}C err={err}"
            )
        else:
            self.get_logger().info(
                f"CAN 0x{message.arbitration_id:X} pos={pos_deg:.1f}° ({pos_rad:.3f} rad)"
            )

        # for msg in self.bus:
        #     print(f"Received message: {msg}")

    def destroy_node(self):
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelTwistStampedSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
