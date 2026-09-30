#!/usr/bin/env python3
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import AccelWithCovarianceStamped
from tf_transformations import quaternion_from_euler


class pass_through_ekf(Node):
    def __init__(self):
        super().__init__("pass_through_ekf")
        self.get_logger().info("pass through ekf node started")
        self.declare_parameter("x", 5.0)
        self.declare_parameter("y", 5.0)
        self.declare_parameter("yaw", 90.0)
        self.declare_parameter("vx", 5.0)
        self.declare_parameter("vy", 5.0)
        self.declare_parameter("d_yaw", 5.0)
        self.declare_parameter("ax", 5.0)
        self.declare_parameter("ay", 5.0)

        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 1)
        self.accel_pub = self.create_publisher(AccelWithCovarianceStamped, '/accel/filtered', 1)

        self.timer = self.create_timer(1/2, self._on_timer)

    def _on_timer(self):
        odom = Odometry()

        odom.pose.pose.position.x = float(self.get_parameter('x').value)
        odom.pose.pose.position.y = float(self.get_parameter('y').value)
        q = quaternion_from_euler(0.0, 0.0, float(self.get_parameter('yaw').value))
        odom.pose.pose.orientation.x = q[0] 
        odom.pose.pose.orientation.y = q[1] 
        odom.pose.pose.orientation.z = q[2] 
        odom.pose.pose.orientation.w = q[3] 
        odom.twist.twist.linear.x = float(self.get_parameter('vx').value)
        odom.twist.twist.linear.y = float(self.get_parameter('vy').value)
        odom.twist.twist.angular.z = float(self.get_parameter('d_yaw').value)

        accel = AccelWithCovarianceStamped()
        accel.accel.accel.linear.x = float(self.get_parameter('ax').value)
        accel.accel.accel.linear.x = float(self.get_parameter('ax').value)

        self.odom_pub.publish(odom)
        self.accel_pub.publish(accel)

def main(args=None):
    rclpy.init(args=args)
    node = pass_through_ekf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()