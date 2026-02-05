#!/usr/bin/env python3
import sys
import termios
import tty
from typing import Optional

import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Twist,
    TwistStamped,
)
from rclpy.node import Node  # pyright: ignore[reportMissingImports]


class KeyController(Node):
    node_instance: Optional["KeyController"] = None

    def __init__(self):
        super().__init__("keyboard_controller")
        KeyController.node_instance = self

        # Publish TwistStamped as the tutorial's bridge expects
        self.publisher = self.create_publisher(TwistStamped, "/demo/cmd_vel", 1)

        self.linear_speed = 0.2  # m/s
        self.angular_speed = 0.3  # rad/s

        # self.command_message = Twist()
        self.create_timer(0.1, self.publish_command)

        # Prepare terminal in raw mode (no Enter needed)
        try:
            self.settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        except Exception as e:
            self.get_logger().warn(
                f"Terminal raw mode not available: {e}. "
                "Run this node in a regular terminal, not inside a backgrounded launch."
            )

        self.get_logger().info("Dumb controller started.")

    def clip_speed(self, cmd: Twist) -> Twist:
        cmd.linear.x = min(max(cmd.linear.x, -self.linear_speed), self.linear_speed)
        cmd.angular.z = min(max(cmd.angular.z, -self.angular_speed), self.angular_speed)
        return cmd

    def publish_command(self):

        cmd = self.controller_state_machine()
        cmd = self.clip_speed(cmd)

        # Wrap into TwistStamped and publish
        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()
        ts.header.frame_id = "base_link"  # Jsp si ca devrait etre base_footprint
        ts.twist = cmd
        self.publisher.publish(ts)

    def controller_state_machine(self) -> Twist:
        command_message = Twist()
        command_message.linear.x = self.linear_speed

        return command_message

    def destroy_node(self):
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    controller = KeyController()
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
