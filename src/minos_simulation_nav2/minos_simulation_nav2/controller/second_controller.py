#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped


class WallFollower(Node):

    def __init__(self):
        super().__init__("wall_follower")

        # Parameters
        self.declare_parameter("scan_topic", "/scan")
        scan_topic = self.get_parameter("scan_topic").value

        # Publisher (TwistStamped like your second script)
        self.publisher = self.create_publisher(TwistStamped, "/demo/cmd_vel", 10)

        # Laser subscriber with QoS
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, sensor_qos
        )

        self.get_logger().info(f"Subscribed to LaserScan on: {scan_topic}")

        # Wall follower state
        self.regions = {
            "right": 0,
            "fright": 0,
            "front": 0,
            "fleft": 0,
            "left": 0,
        }

        self.state = 0
        self.state_dict = {
            0: "find the wall",
            1: "turn left",
            2: "follow the wall",
        }

        # Timer for publishing commands
        self.create_timer(0.05, self.publish_command)  # 20 Hz

    # ---------------------------------------------------------
    # Laser callback
    # ---------------------------------------------------------
    def scan_callback(self, msg: LaserScan):
        # Same segmentation logic as your ROS1 script
        self.regions = {
            "right": min(msg.ranges[0:143]),
            "fright":min(msg.ranges[144:287]),
            "front": min(msg.ranges[288:431]),
            "fleft": min(msg.ranges[432:575]),
            "left": min(msg.ranges[576:713]),
        }        
        self.take_action()

    # ---------------------------------------------------------
    # State machine logic
    # ---------------------------------------------------------
    def change_state(self, new_state):
        if new_state != self.state:
            self.get_logger().info(
                f"Wall follower - [{new_state}] - {self.state_dict[new_state]}"
            )
            self.state = new_state

    def take_action(self):
        r = self.regions
        d = 1.5

        if r["front"] > d and r["fleft"] > d and r["fright"] > d:
            self.change_state(0)
        elif r["front"] < d and r["fleft"] > d and r["fright"] > d:
            self.change_state(1)
        elif r["front"] > d and r["fleft"] > d and r["fright"] < d:
            self.change_state(2)
        elif r["front"] > d and r["fleft"] < d and r["fright"] > d:
            self.change_state(0)
        elif r["front"] < d and r["fleft"] > d and r["fright"] < d:
            self.change_state(1)
        elif r["front"] < d and r["fleft"] < d and r["fright"] > d:
            self.change_state(1)
        elif r["front"] < d and r["fleft"] < d and r["fright"] < d:
            self.change_state(1)
        elif r["front"] > d and r["fleft"] < d and r["fright"] < d:
            self.change_state(0)
        else:
            self.get_logger().info(f"Unknown case: {r}")

    # ---------------------------------------------------------
    # Behaviors
    # ---------------------------------------------------------
    def find_wall(self):
        msg = TwistStamped()
        msg.twist.linear.x = 0.2
        msg.twist.angular.z = -0.3
        return msg

    def turn_left(self):
        msg = TwistStamped()
        msg.twist.angular.z = 0.3
        return msg

    def follow_the_wall(self):
        msg = TwistStamped()
        msg.twist.linear.x = 0.5
        return msg

    # ---------------------------------------------------------
    # Publish command
    # ---------------------------------------------------------
    def publish_command(self):
        if self.state == 0:
            msg = self.find_wall()
        elif self.state == 1:
            msg = self.turn_left()
        elif self.state == 2:
            msg = self.follow_the_wall()
        else:
            self.get_logger().error("Unknown state!")
            return

        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
