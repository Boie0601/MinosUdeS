#!/usr/bin/env python3
import math
import struct
from typing import Optional, TypedDict

import can
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from minos_application.config.constants import (
    CAN_PACKET_SET_RPM,
    DISTANCE_ENTRE_ROUES,
    DRIVE_BASE_ID,
    DRIVE_LEFT_ID,
    DRIVE_RIGHT_ID,
    LEFT_MOTOR_DIRECTION,
    POLE_PAIRS,
    RAD_S_TO_RPM,
    RAYON_ROUE,
    RIGHT_MOTOR_DIRECTION,
)
from minos_interfaces.msg import MotorState as MotorStateMsg


class MotorStateData(TypedDict):
    pos_deg: int
    pos_rad: int
    spd_erpm: int
    cur_a: int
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


class CmdVelTwistSubscriber(Node):
    """
    Subscribes to a cmd_vel topic publishing geometry_msgs/Twist.
    """

    def __init__(self):
        super().__init__("cmd_vel_Twist_subscriber")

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
        self.sub = self.create_subscription(Twist, topic, self._callback, qos)

        self.get_logger().info(
            f"Subscribed to {topic} (geometry_msgs/Twist) | "
            f"QoS reliability={reliability_str}, depth={depth}"
        )

        self.v_left_erpm = 0
        self.v_right_erpm = 0

        self.left_motor_state: Optional[MotorStateData] = None
        self.right_motor_state: Optional[MotorStateData] = None

        self.motor_left_state_pub = self.create_publisher(
            MotorStateMsg, "/motor_left_state", 20
        )
        self.motor_right_state_pub = self.create_publisher(
            MotorStateMsg, "/motor_right_state", 20
        )

        self.bus = None
        try:
            self.bus = can.Bus(interface="socketcan", channel="can0")
            print("CAN bus initialized successfully")
        except can.CanError as e:
            print(f"CAN bus initialization failed: {e}")

        self.send_timer = self.create_timer(0.02, self.send_can_message)
        self.read_timer = self.create_timer(0.01, self.read_can_message)

    def _callback(self, msg: Twist):
        # If you want to consume the values (e.g., drive robot), do it here.
        lin = msg.linear
        ang = msg.angular

        self.get_logger().info(
            f"lin(x,y,z)=({lin.x:.3f}, {lin.y:.3f}, {lin.z:.3f}) "
            f"ang(x,y,z)=({ang.x:.3f}, {ang.y:.3f}, {ang.z:.3f})"
        )

        # Speed of each wheel
        # m/s
        v_left_ms = lin.x - ang.z * DISTANCE_ENTRE_ROUES / 2
        v_right_ms = lin.x + ang.z * DISTANCE_ENTRE_ROUES / 2

        # rad/s
        v_left_rads = v_left_ms / RAYON_ROUE
        v_right_rads = v_right_ms / RAYON_ROUE

        # RPM
        v_left_rpm = v_left_rads * RAD_S_TO_RPM * LEFT_MOTOR_DIRECTION
        v_right_rpm = v_right_rads * RAD_S_TO_RPM * RIGHT_MOTOR_DIRECTION

        self.v_left_erpm = mech_rpm_to_erpm(mech_rpm=v_left_rpm)
        self.v_right_erpm = mech_rpm_to_erpm(mech_rpm=v_right_rpm)

        # v_left_rpm_int32 = int(np.int32(v_left_rpm))
        # v_right_rpm_int32 = int(np.int32(v_right_rpm))

        # Send CAN messages
        # self.send_can_message(v_left_erpm, DRIVE_LEFT_ID)
        # self.send_can_message(v_right_rpm, drive_right_id) # mettre le bus aussi i guess

    def publish_motor_state(self, can_id: int, state: MotorStateData, motor_state_pub):
        msg = MotorStateMsg()
        msg.stamp = state["stamp"].to_msg()
        msg.can_id = can_id
        msg.pos_deg = int(state["pos_deg"])
        msg.pos_rad = int(state["pos_rad"])
        msg.spd_erpm = int(state["spd_erpm"])
        msg.cur_a = int(state["cur_a"])
        msg.temp_c = int(state["temp_c"])
        msg.err = int(state["err"])

        motor_state_pub.publish(msg)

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

        try:
            self.bus.send(msg_right)
            print(
                f"Message erpm sent on {DRIVE_RIGHT_ID} with erpm {self.v_right_erpm}"
            )
        except can.CanError as e:
            print(f"Message send failed: {e}")

    def read_can_message(self):
        if self.bus is None:
            return

        # Short timeout to avoid blocking ROS executor
        while True:
            message = self.bus.recv(timeout=0.0)  # non-blocking poll
            if message is None:
                break
                # self.get_logger().info(f"Received CAN: {message}")

            data = message.data
            # Position = int16 from Data[0..1], big-endian, scaled by 0.1 degree
            pos_raw = int.from_bytes(data[0:2], byteorder="big", signed=True)
            pos_deg = pos_raw * 0.1  # degrees
            pos_rad = math.radians(pos_deg)

            # Optional: also decode other fields from the same frame

            if len(data) < 8:
                continue

            spd_raw = int.from_bytes(data[2:4], byteorder="big", signed=True)
            cur_raw = int.from_bytes(data[4:6], byteorder="big", signed=True)
            temp_c = int.from_bytes(data[6:7], byteorder="big", signed=True)
            err = data[7]

            spd_erpm = spd_raw * 10.0  # electrical RPM
            cur_a = cur_raw * 0.01  # amps

            state: MotorStateData = {
                "pos_deg": pos_deg,
                "pos_rad": pos_rad,
                "spd_erpm": spd_erpm,
                "cur_a": cur_a,
                "temp_c": temp_c,
                "err": err,
                "stamp": self.get_clock().now(),
            }

            if message.arbitration_id == DRIVE_BASE_ID + DRIVE_LEFT_ID:
                state["spd_erpm"] *= LEFT_MOTOR_DIRECTION
                self.left_motor_state = state
                self.publish_motor_state(
                    message.arbitration_id, state, self.motor_left_state_pub
                )
            elif message.arbitration_id == DRIVE_BASE_ID + DRIVE_RIGHT_ID:
                state["spd_erpm"] *= RIGHT_MOTOR_DIRECTION
                self.right_motor_state = state
                self.publish_motor_state(
                    message.arbitration_id, state, self.motor_right_state_pub
                )

            self.get_logger().info(
                f"CAN 0x{message.arbitration_id:X} pos={pos_deg:.1f}° ({pos_rad:.3f} rad) "
                f"spd={spd_erpm:.1f} eRPM cur={cur_a:.2f} A temp={temp_c}C err={err}"
            )

    def destroy_node(self):
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelTwistSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()