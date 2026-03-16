#!/usr/bin/env python3
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node

L = 0.34  # wheel separation (m)
R = 0.07  # wheel radius (m)
CMD_TIMEOUT = 0.5  # seconds


def rad_s_to_rpm(w):
    return w * 60.0 / (2.0 * math.pi)


class TwistToDriver(Node):
    def __init__(self):
        super().__init__("twist_to_driver")
        self.sub = self.create_subscription(Twist, "/diff_cont/cmd_vel", self.cb, 10)
        self.timer = self.create_timer(0.02, self.on_timer)  # 50 Hz
        self.last_cmd_time = 0.0
        self.v = 0.0
        self.w = 0.0
        # Open serial/CAN here
        self.ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0.01)

    def cb(self, msg: Twist):
        self.v = float(msg.linear.x)
        self.w = float(msg.angular.z)
        self.last_cmd_time = time.time()

    def on_timer(self):
        # Watchdog
        if time.time() - self.last_cmd_time > CMD_TIMEOUT:
            self.send_rpm(0.0, 0.0)
            return

        v_r = self.v + (self.w * L / 2.0)
        v_l = self.v - (self.w * L / 2.0)
        w_r = v_r / R
        w_l = v_l / R
        rpm_r = rad_s_to_rpm(w_r)
        rpm_l = rad_s_to_rpm(w_l)

        # Optional: clamp to safe limits
        rpm_max = 300.0
        rpm_r = max(-rpm_max, min(rpm_max, rpm_r))
        rpm_l = max(-rpm_max, min(rpm_max, rpm_l))

        self.send_rpm(rpm_l, rpm_r)

    def send_rpm(self, left_rpm: float, right_rpm: float):
        # Replace with your driver protocol. Example CSV:
        packet = f"{left_rpm:.1f},{right_rpm:.1f}\n".encode()
        self.ser.write(packet)


def main():
    rclpy.init()
    node = TwistToDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
