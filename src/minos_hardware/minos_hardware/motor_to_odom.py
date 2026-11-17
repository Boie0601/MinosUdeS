#!/usr/bin/env python3
import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import TransformStamped

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from minos_hardware.config.constants import (
    DISTANCE_ENTRE_ROUES,
    GEAR_RATIO,
    LEFT_CAN_ID,
    POLE_PAIRS,
    RAYON_ROUE,
    RIGHT_CAN_ID,
)
from minos_interfaces.msg import MotorState

# s, if no motor feedback is received within this delay, assume the wheels are stopped
MOTOR_TIMEOUT = 0.2


class MotorStateToOdom(Node):
    def __init__(self):
        super().__init__("motor_state_to_odom")

        # ---- Parameters ----
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")

        left_motor_state_topic = "/motor_left_state"
        right_motor_state_topic = "/motor_right_state"

        odom_topic = "/odom"
        joint_topic = "/joint_states"

        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value

        publish_rate_hz = 100.0
        self.stale_timeout_sec = 0.5

        # ---- State ----
        self.left_state: Optional[MotorState] = None
        self.right_state: Optional[MotorState] = None
        self.last_left_rx_time = 0.0
        self.last_right_rx_time = 0.0

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_time = self.get_clock().now()

        # ---- Joint State ----
        self.motor_position_is_motor_side = True
        self.left_wheel_joint_name = "roue_2_joint"
        self.right_wheel_joint_name = "roue_1_joint"

        self.left_joint_sign = 1.0
        self.right_joint_sign = 1.0

        self.left_joint_pos = 0.0
        self.right_joint_pos = 0.0
        # ---- ROS interfaces ----
        self.sub_left_wheel = self.create_subscription(
            MotorState, left_motor_state_topic, self.left_motor_state_callback, 20
        )

        self.sub_right_wheel = self.create_subscription(
            MotorState, right_motor_state_topic, self.right_motor_state_callback, 20
        )

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 20)
        # self.tf_broadcaster = TransformBroadcaster(self)
        self.joint_state_pub = self.create_publisher(JointState, joint_topic, 20)

        self.timer = self.create_timer(1.0 / publish_rate_hz, self.publish_odom)

        self.get_logger().info(
            f"Publishing odom from {left_motor_state_topic} + {right_motor_state_topic} -> {odom_topic}, "
            f"left_id=0x{LEFT_CAN_ID:X}, right_id=0x{RIGHT_CAN_ID:X}"
        )

    def left_motor_state_callback(self, msg: MotorState):
        self.left_state = msg
        self.last_left_rx_time = time.monotonic()
        # self.get_logger().info(
        #     f"Moteur GAUCHE - ID: {msg.can_id} | RPM: {msg.spd_erpm:.2f} | Temp: {msg.temp_c}°C")

    def right_motor_state_callback(self, msg: MotorState):
        self.right_state = msg
        self.last_right_rx_time = time.monotonic()
        # self.get_logger().info(
        #     f"Moteur DROIT  - ID: {msg.can_id} | RPM: {msg.spd_erpm:.2f} | Temp: {msg.temp_c}°C")

    def erpm_to_wheel_linear_speed(self, spd_erpm: float) -> float:
        """
        Convert CubeMars electrical RPM -> wheel linear speed (m/s).
        """
        rpm_mech = spd_erpm / POLE_PAIRS / GEAR_RATIO
        omega = rpm_mech * 2.0 * math.pi / 60.0
        v = omega * RAYON_ROUE
        return v

    def state_is_fresh(self, msg: MotorState) -> bool:
        msg_time = Time.from_msg(msg.stamp)
        age = (self.get_clock().now() - msg_time).nanoseconds * 1e-9
        return age <= self.stale_timeout_sec

    def erpm_to_wheel_angular_speed(self, spd_erpm: float) -> float:
        """
        Convert electrical RPM -> wheel angular speed (rad/s).
        """
        rpm_mech = spd_erpm / POLE_PAIRS / GEAR_RATIO
        omega = rpm_mech * 2.0 * math.pi / 60.0
        return omega

    def publish_joint_states(self, now, dt: float, left_vel: float, right_vel: float):
        # left_vel / right_vel: wheel angular velocities in rad/s

        self.left_joint_pos += left_vel * dt
        self.right_joint_pos += right_vel * dt

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = [self.left_wheel_joint_name, self.right_wheel_joint_name]
        js.position = [
            self.left_joint_sign * self.left_joint_pos,
            self.right_joint_sign * self.right_joint_pos,
        ]
        js.velocity = [
            self.left_joint_sign * left_vel,
            self.right_joint_sign * right_vel,
        ]
        js.effort = []

        self.joint_state_pub.publish(js)

    def publish_odom(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        self.last_time = now

        # Need both wheels
        if self.left_state is None or self.right_state is None:
            return

        # Reject stale states
        # if not self.state_is_fresh(self.left_state) or not self.state_is_fresh(
        #     self.right_state
        # ):
        #     self.get_logger().warn(
        #         "Motor state stale, skipping odom update", throttle_duration_sec=1.0
        #     )
        #     return

        # Watchdog: if motor feedback stopped arriving (PLC stop, e-stop, lost connection),
        # assume zero velocity instead of integrating the last received speed forever.
        # Keep publishing /odom (with zero twist) so the EKF does not coast on its last velocity.
        t = time.monotonic()
        if (
            t - self.last_left_rx_time > MOTOR_TIMEOUT
            or t - self.last_right_rx_time > MOTOR_TIMEOUT
        ):
            self.get_logger().warn(
                "Motor feedback timeout, assuming zero velocity",
                throttle_duration_sec=1.0,
            )
            left_w = right_w = 0.0
        else:
            left_w = self.erpm_to_wheel_angular_speed(self.left_state.spd_erpm)
            right_w = self.erpm_to_wheel_angular_speed(self.right_state.spd_erpm)

        # Wheel linear velocities (m/s)
        v_left = left_w * RAYON_ROUE
        v_right = right_w * RAYON_ROUE

        # Publish joint states for RViz / robot_state_publisher
        self.publish_joint_states(now, dt, left_w, right_w)

        # Differential-drive kinematics
        v = 0.5 * (v_left + v_right)
        w = (v_right - v_left) / DISTANCE_ENTRE_ROUES

        # Integrate pose
        self.yaw += w * dt
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt

        # yaw -> quaternion
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        # ---- Publish Odometry ----
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        # Twist is in child_frame_id (base_link)
        odom.twist.twist.linear.x = v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = w

        # Pour ajuster: That is the right mental model: measure the typical error, then square it.
        # Very basic covariance placeholders (tune later!)

        BIG = 1e3

        # Pose covariance (x, y, z, roll, pitch, yaw)
        odom.pose.covariance = [0.0] * 36
        odom.pose.covariance[0] = 0.03**2  # x
        odom.pose.covariance[7] = 0.03**2  # y
        odom.pose.covariance[14] = BIG  # z (unmeasured)
        odom.pose.covariance[21] = BIG  # roll (unmeasured)
        odom.pose.covariance[28] = BIG  # pitch (unmeasured)
        odom.pose.covariance[35] = (5.0 * math.pi / 180.0) ** 2  # yaw

        # Twist covariance (vx, vy, vz, vroll, vpitch, vyaw)
        odom.twist.covariance = [0.0] * 36
        odom.twist.covariance[0] = 0.02**2  # vx
        odom.twist.covariance[7] = 0.01**2  # vy = 0 constraint for diff-drive
        odom.twist.covariance[14] = BIG  # vz (unmeasured)
        odom.twist.covariance[21] = BIG  # vroll (unmeasured)
        odom.twist.covariance[28] = BIG  # vpitch (unmeasured)
        odom.twist.covariance[35] = (2.0 * math.pi / 180.0) ** 2  # wz

        self.odom_pub.publish(odom)

        # y000000000000000000000000000000000000000000000 NE PAS LE FAIRE SI ON UTILISE EKF y000000000000000000000000000000000000000000000
        # ---- Publish TF odom -> base_link ----
        # tf_msg = TransformStamped()
        # tf_msg.header.stamp = odom.header.stamp
        # tf_msg.header.frame_id = self.odom_frame
        # tf_msg.child_frame_id = self.base_frame
        # tf_msg.transform.translation.x = self.x
        # tf_msg.transform.translation.y = self.y
        # tf_msg.transform.translation.z = 0.0
        # tf_msg.transform.rotation.z = qz
        # tf_msg.transform.rotation.w = qw

        # self.tf_broadcaster.sendTransform(tf_msg)

        # TF odom -> base_footprint is intentionally NOT published here.
        # robot_localization EKF is the single owner of that transform.


def main(args=None):
    rclpy.init(args=args)
    node = MotorStateToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
