#!/usr/bin/env python3
import math
from typing import Optional

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformBroadcaster

from minos_application.config.constants import (
    DISTANCE_ENTRE_ROUES,
    GEAR_RATIO,
    LEFT_CAN_ID,
    POLE_PAIRS,
    RAYON_ROUE,
    RIGHT_CAN_ID,
)
from minos_interfaces.msg import MotorState


class MotorStateToOdom(Node):
    def __init__(self):
        super().__init__("motor_state_to_odom")

        # ---- Parameters ----
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        motor_state_topic = "/motor_state"
        odom_topic = "/odom"
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value

        publish_rate_hz = 100.0
        self.stale_timeout_sec = 0.2

        # ---- State ----
        self.left_state: Optional[MotorState] = None
        self.right_state: Optional[MotorState] = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_time = self.get_clock().now()

        # ---- ROS interfaces ----
        self.sub = self.create_subscription(
            MotorState, motor_state_topic, self.motor_state_callback, 20
        )

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / publish_rate_hz, self.publish_odom)

        self.get_logger().info(
            f"Publishing odom from {motor_state_topic} -> {odom_topic}, "
            f"left_id=0x{LEFT_CAN_ID:X}, right_id=0x{RIGHT_CAN_ID:X}"
        )

    def motor_state_callback(self, msg: MotorState):
        if msg.can_id == LEFT_CAN_ID:
            self.left_state = msg
        elif msg.can_id == RIGHT_CAN_ID:
            self.right_state = msg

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
        if not self.state_is_fresh(self.left_state) or not self.state_is_fresh(
            self.right_state
        ):
            self.get_logger().warn(
                "Motor state stale, skipping odom update", throttle_duration_sec=1.0
            )
            return

        # Convert each wheel speed from eRPM to linear velocity
        v_left = self.erpm_to_wheel_linear_speed(self.left_state.spd_erpm)
        v_right = self.erpm_to_wheel_linear_speed(self.right_state.spd_erpm)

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

        # Very basic covariance placeholders (tune later!)
        odom.pose.covariance[0] = 0.05  # x
        odom.pose.covariance[7] = 0.05  # y
        odom.pose.covariance[35] = 0.1  # yaw

        odom.twist.covariance[0] = 0.1  # vx
        odom.twist.covariance[35] = 0.2  # wz

        self.odom_pub.publish(odom)

        # ---- Publish TF odom -> base_link ----
        tf_msg = TransformStamped()
        tf_msg.header.stamp = odom.header.stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(tf_msg)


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
