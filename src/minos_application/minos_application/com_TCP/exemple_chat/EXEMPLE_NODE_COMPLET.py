#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS 2 Jazzy - Option 2: Direct cmd_vel → Motor driver with integrated odometry.

Features:
- Subscribes /cmd_vel (Twist) and optionally /cmd_vel (TwistStamped) via parameter
- Kinematics for differential drive
- Watchdog timeout (stops motors if commands stale)
- Accel & velocity limiting
- Reads encoders → publishes /odom and TF (odom → base_link)
- (Optional) publishes /joint_states (easy to enable)

Author: Simon-ready scaffold
"""

import math
import time
from typing import Optional, Tuple

import rclpy
import tf2_ros
from geometry_msgs.msg import Quaternion, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf_transformations import quaternion_from_euler


# -----------------------------
# Replace this with your driver
# -----------------------------
class MotorDriver:
    """
    Example driver stub to be replaced with your own implementation.
    Implement these methods to talk to your motor controller(s).
    """

    def __init__(self, port: str, baud: int, max_rpm: float = 300.0):
        # Example: serial, can, socket...
        self.port = port
        self.baud = baud
        self.max_rpm = max_rpm
        # self.ser = serial.Serial(port, baud, timeout=0.001)

        # For demo purposes, keep internal counters for encoders:
        self._abs_left_ticks = 0
        self._abs_right_ticks = 0
        self._ticks_per_rev = 2048  # update to your encoder CPR
        self._last_cmd_time = time.time()

    def connect(self):
        # Open bus; do protocol hello/enable if required
        pass

    def enable(self):
        # Send enable to drivers
        pass

    def disable(self):
        # Send disable/stop to drivers
        self.set_wheel_speeds_rad_s(0.0, 0.0)

    def set_wheel_speeds_rad_s(self, left_rad_s: float, right_rad_s: float):
        """
        Convert rad/s to your driver units (e.g., RPM, duty) and send.
        Here we just clamp to max RPM; replace with real protocol writes.
        """

        def rad_s_to_rpm(w):
            return w * 60.0 / (2.0 * math.pi)

        left_rpm = max(-self.max_rpm, min(self.max_rpm, rad_s_to_rpm(left_rad_s)))
        right_rpm = max(-self.max_rpm, min(self.max_rpm, rad_s_to_rpm(right_rad_s)))

        # Example (CSV): self.ser.write(f"{left_rpm:.1f},{right_rpm:.1f}\n".encode())
        # Keep some fake encoder motion for demo (REMOVE in real driver):
        dt = max(0.0, time.time() - self._last_cmd_time)
        self._last_cmd_time = time.time()
        # Fake ticks using rpm back-calculation: ticks = rev * CPR
        left_rev = left_rpm / 60.0 * dt
        right_rev = right_rpm / 60.0 * dt
        self._abs_left_ticks += int(left_rev * self._ticks_per_rev)
        self._abs_right_ticks += int(right_rev * self._ticks_per_rev)

    def read_encoder_deltas(self) -> Tuple[int, int]:
        """
        Return (delta_left_ticks, delta_right_ticks) since last call.
        In real hardware, read from MCU/driver; keep last absolute counts.
        """
        # Example read absolute encoders from device here...
        # For stub: just return 0 (no change) unless set_wheel_speeds updated them.
        # In a real driver, you'd cache last absolute and compute delta.
        dl = 0
        dr = 0
        # If you keep absolute encoders locally, implement deltas here.
        return (dl, dr)

    # If your device gives ABS counts, provide a helper:
    def read_encoder_absolute(self) -> Tuple[int, int]:
        return (self._abs_left_ticks, self._abs_right_ticks)


class TwistToMotorNode(Node):
    def __init__(self):
        super().__init__("twist_to_motor")

        # -----------------------------
        # Parameters (can be set via ROS)
        # -----------------------------
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("enable_stamped_cmd_vel", False)  # Nav2 default: False
        self.declare_parameter(
            "wheel_separation", 0.34
        )  # [m] distance between wheel centers (L)
        self.declare_parameter("wheel_radius", 0.07)  # [m] wheel radius (R)
        self.declare_parameter("encoder_cpr", 2048)  # ticks per wheel revolution
        self.declare_parameter("control_rate", 50.0)  # [Hz]
        self.declare_parameter("cmd_timeout", 0.5)  # [s] watchdog for stale cmd_vel
        self.declare_parameter("max_wheel_rad_s", 50.0)  # [rad/s] ~ 477 rpm
        self.declare_parameter("max_lin_accel", 1.5)  # [m/s^2] slew limit
        self.declare_parameter("max_ang_accel", 4.0)  # [rad/s^2] slew limit
        self.declare_parameter("publish_joint_states", False)
        self.declare_parameter("left_wheel_joint", "left_wheel_joint")
        self.declare_parameter("right_wheel_joint", "right_wheel_joint")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("driver.port", "/dev/ttyACM0")
        self.declare_parameter("driver.baud", 115200)
        self.declare_parameter("driver.max_rpm", 300.0)

        self.cmd_vel_topic = (
            self.get_parameter("cmd_vel_topic").get_parameter_value().string_value
        )
        self.use_stamped = (
            self.get_parameter("enable_stamped_cmd_vel")
            .get_parameter_value()
            .bool_value
        )
        self.L = float(self.get_parameter("wheel_separation").value)
        self.R = float(self.get_parameter("wheel_radius").value)
        self.encoder_cpr = int(self.get_parameter("encoder_cpr").value)
        self.ctrl_hz = float(self.get_parameter("control_rate").value)
        self.dt = 1.0 / self.ctrl_hz
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.max_wheel_rad_s = float(self.get_parameter("max_wheel_rad_s").value)
        self.max_lin_accel = float(self.get_parameter("max_lin_accel").value)
        self.max_ang_accel = float(self.get_parameter("max_ang_accel").value)
        self.pub_js = bool(self.get_parameter("publish_joint_states").value)
        self.joint_l = self.get_parameter("left_wheel_joint").value
        self.joint_r = self.get_parameter("right_wheel_joint").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        port = self.get_parameter("driver.port").value
        baud = int(self.get_parameter("driver.baud").value)
        max_rpm = float(self.get_parameter("driver.max_rpm").value)

        # -----------------------------
        # Driver
        # -----------------------------
        self.driver = MotorDriver(port=port, baud=baud, max_rpm=max_rpm)
        self.driver.connect()
        self.driver.enable()

        # -----------------------------
        # Runtime state
        # -----------------------------
        self.last_cmd_time = self.get_clock().now()
        self.cmd_v = 0.0  # [m/s] commanded
        self.cmd_w = 0.0  # [rad/s] commanded
        self.fb_v = 0.0  # [m/s] feedback (from encoders)
        self.fb_w = 0.0  # [rad/s]
        self.x = 0.0  # [m] odom pose
        self.y = 0.0
        self.yaw = 0.0  # [rad]
        self.last_abs_left = None
        self.last_abs_right = None

        # Slew-limited command memory
        self.curr_v = 0.0
        self.curr_w = 0.0

        # -----------------------------
        # ROS I/O
        # -----------------------------
        if self.use_stamped:
            self.get_logger().info(
                f"Subscribing to {self.cmd_vel_topic} as TwistStamped"
            )
            self.sub_cmd = self.create_subscription(
                TwistStamped, self.cmd_vel_topic, self.cb_cmd_vel_stamped, 10
            )
        else:
            self.get_logger().info(f"Subscribing to {self.cmd_vel_topic} as Twist")
            self.sub_cmd = self.create_subscription(
                Twist, self.cmd_vel_topic, self.cb_cmd_vel, 10
            )

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        if self.pub_js:
            self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Control loop timer
        self.timer = self.create_timer(self.dt, self.on_timer)

        self.get_logger().info("twist_to_motor node is up.")

    # --------------- Callbacks ---------------
    def cb_cmd_vel(self, msg: Twist):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def cb_cmd_vel_stamped(self, msg: TwistStamped):
        # Optionally reject stale commands: compare msg.header.stamp to now()
        self.cmd_v = float(msg.twist.linear.x)
        self.cmd_w = float(msg.twist.angular.z)
        self.last_cmd_time = self.get_clock().now()

    # --------------- Control Loop ---------------
    def on_timer(self):
        now = self.get_clock().now()
        # Watchdog: stop if stale
        if (now - self.last_cmd_time) > Duration(seconds=self.cmd_timeout):
            target_v, target_w = 0.0, 0.0
        else:
            target_v, target_w = self.cmd_v, self.cmd_w

        # Slew-rate limit (acceleration limits)
        self.curr_v = self._slew(self.curr_v, target_v, self.max_lin_accel * self.dt)
        self.curr_w = self._slew(self.curr_w, target_w, self.max_ang_accel * self.dt)

        # Kinematics: body v,w → left/right wheel rad/s
        v_r = self.curr_v + (self.curr_w * self.L / 2.0)
        v_l = self.curr_v - (self.curr_w * self.L / 2.0)
        w_r = v_r / self.R
        w_l = v_l / self.R

        # Saturate by wheel speed limit
        w_r = max(-self.max_wheel_rad_s, min(self.max_wheel_rad_s, w_r))
        w_l = max(-self.max_wheel_rad_s, min(self.max_wheel_rad_s, w_l))

        # Send to driver
        self.driver.set_wheel_speeds_rad_s(left_rad_s=w_l, right_rad_s=w_r)

        # Read encoders and integrate odom
        self._update_odometry()

        # Publish odom and TF
        self._publish_odom_and_tf(now)

        # (Optional) joint states
        if self.pub_js:
            self._publish_joint_states(now)

    # --------------- Helpers ---------------
    @staticmethod
    def _slew(curr: float, target: float, max_delta: float) -> float:
        if target > curr + max_delta:
            return curr + max_delta
        elif target < curr - max_delta:
            return curr - max_delta
        return target

    def _update_odometry(self):
        """
        Compute odom from encoder deltas (ticks) → wheel angle → arc traveled.
        Uses midpoint integration.
        """
        # Example: prefer absolute if available
        abs_l, abs_r = self.driver.read_encoder_absolute()
        if self.last_abs_left is None:
            self.last_abs_left, self.last_abs_right = abs_l, abs_r
            return

        dl_ticks = abs_l - self.last_abs_left
        dr_ticks = abs_r - self.last_abs_right
        self.last_abs_left, self.last_abs_right = abs_l, abs_r

        if dl_ticks == 0 and dr_ticks == 0:
            self.fb_v, self.fb_w = 0.0, 0.0
            return

        tick_to_rad = 2.0 * math.pi / float(self.encoder_cpr)
        dtheta_l = dl_ticks * tick_to_rad
        dtheta_r = dr_ticks * tick_to_rad

        # Distance each wheel traveled
        dl = dtheta_l * self.R
        dr = dtheta_r * self.R

        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / self.L

        # Integrate pose (midpoint)
        if abs(dth) < 1e-9:
            self.x += ds * math.cos(self.yaw)
            self.y += ds * math.sin(self.yaw)
        else:
            self.x += ds * math.cos(self.yaw + dth / 2.0)
            self.y += ds * math.sin(self.yaw + dth / 2.0)
        self.yaw = self._normalize_angle(self.yaw + dth)

        # Feedback twist (estimate)
        dt = self.dt
        self.fb_v = ds / dt
        self.fb_w = dth / dt

    def _publish_odom_and_tf(self, now):
        # Odometry msg
        odom = Odometry()
        odom.header = Header()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        # Pose
        q = quaternion_from_euler(0.0, 0.0, self.yaw)
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])

        # Twist (in child frame)
        odom.twist.twist.linear.x = self.fb_v
        odom.twist.twist.angular.z = self.fb_w

        # Simple covariances (tune per your robot)
        odom.pose.covariance[0] = 0.02  # x
        odom.pose.covariance[7] = 0.02  # y
        odom.pose.covariance[35] = 0.05  # yaw
        odom.twist.covariance[0] = 0.02
        odom.twist.covariance[35] = 0.05

        self.odom_pub.publish(odom)

        # TF: odom → base_link
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

    def _publish_joint_states(self, now):
        # Minimal JS (position only); integrate if you track wheel angles
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = [self.joint_l, self.joint_r]
        # If you maintain absolute wheel angles, publish them here.
        js.position = [0.0, 0.0]
        self.joint_pub.publish(js)

    @staticmethod
    def _normalize_angle(a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))


def main():
    rclpy.init()
    node = TwistToMotorNode()
    try:
        rclpy.spin(node)
    finally:
        node.driver.disable()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
