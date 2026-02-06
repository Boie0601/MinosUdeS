#!/usr/bin/env python3
import math
import sys
import termios
import time
import tty

# from asyncio.unix_events import SelectorEventLoop
from typing import Optional

import numpy as np
import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Twist,
    TwistStamped,
)
from rclpy.node import Node  # pyright: ignore[reportMissingImports]
from rclpy.qos import (  # pyright: ignore[reportMissingImports]
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan  # pyright: ignore[reportMissingImports]


class KeyController(Node):
    node_instance: Optional["KeyController"] = None

    def __init__(self):
        super().__init__("keyboard_controller")
        KeyController.node_instance = self
        self.declare_parameter("scan_topic", "/scan")
        scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value

        # Publisher
        self.publisher = self.create_publisher(TwistStamped, "/demo/cmd_vel", 1)
        rclpy.get_default_context().on_shutdown(self._on_shutdown)

        self.linear_speed = 0.2  # m/s
        self.angular_speed = 0.3  # rad/s
        self.wall_min_angle = 0
        self.wall_min_range = 0.0
        self.wall_angle_deg = 0.0
        self.wall_heading_deg = 0.0

        # Subscribers
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, sensor_qos
        )
        self.get_logger().info(f"Subscribed to LaserScan on: {scan_topic}")

        self.closest_range: float = math.inf
        self.closest_angle: float = 0.0
        self.have_scan: bool = False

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

    def check_indice(self, range: float, indice: int) -> bool:
        precision = 0.07
        return (
            math.isfinite(range)
            and 0 <= indice <= 360
            and (self.wall_min_range - precision)
            <= range
            <= (self.wall_min_range + precision)
        )

    def scan_callback(self, msg: LaserScan):
        """
        Keep minimal state: closest valid point in the scan.
        """
        # TODO: DIVISER CA EN FONCTIONS
        min_r = math.inf
        min_i = -1

        # Find closest valid return
        for i, r in enumerate(msg.ranges):
            # if i == 0:
            # self.get_logger().info(f"R: {r:.2f}m, I: {i}deg")

            if math.isfinite(r) and msg.range_min <= r <= msg.range_max and r < min_r:
                # self.get_logger().info(
                #     f"Min scan distance: {min_r:.2f}m, Angle: {min_i}deg"
                # )
                min_r, min_i = r, i

        if min_i >= 0:
            theta = msg.angle_min + min_i * msg.angle_increment
            self.closest_range = float(min_r)
            self.closest_angle = float(theta)
            self.have_scan = True
        else:
            # No valid returns; mark as no obstacle
            self.closest_range = math.inf
            self.have_scan = False

        if self.have_scan:
            # self.get_logger().info(
            #     f"Min scan distance: {min_r:.2f}m, Angle: {min_i}deg"
            # )
            self.wall_min_angle = min_i
            self.wall_min_range = min_r

            # Detect walls:
            self.wall_datas = []
            for i in range(len(msg.ranges) - min_i):
                # TODO: Trouver une condition de sortie pertinante puisque je scroll de gauche à droite par iteration mais
                # je passe quand meme a travers du tableau :(
                # self.get_logger().info(f"Index: {msg.range_min}")

                if self.check_indice(msg.ranges[min_i - i], min_i - i):
                    self.wall_datas.append((min_i - i, msg.ranges[min_i - i]))
                if self.check_indice(msg.ranges[min_i + i], min_i + i):
                    self.wall_datas.append((min_i + i, msg.ranges[min_i + i]))
            self.wall_datas = list(set(self.wall_datas))
            # self.get_logger().info(
            #     f"Wall data: {
            #         sorted(self.wall_datas, key=lambda x: x[1], reverse=True)
            #     }"
            # )

            # Get wall position angle:
            if self.wall_datas:
                sum_sin = 0.0
                sum_cos = 0.0
                for idx, _r in self.wall_datas:
                    theta = msg.angle_min + idx * msg.angle_increment
                    sum_sin += math.sin(theta)
                    sum_cos += math.cos(theta)
                wall_angle_rad = math.atan2(sum_sin, sum_cos)
                wall_angle_deg = (
                    math.degrees(wall_angle_rad) + 360.0
                ) % 360.0  # normalize to [0,360)
                # self.get_logger().info(f"Wall position angle ≈ {wall_angle_deg:.1f}°")
                self.wall_angle_deg = wall_angle_deg
            else:
                self.get_logger().info("Wall position angle: no points.")

            # Rough wall heading (orientation) in the lidar frame
            if self.wall_datas and len(self.wall_datas) >= 2:
                # Build XY points in lidar frame
                xs, ys = [], []
                for idx, r in self.wall_datas:
                    theta = msg.angle_min + idx * msg.angle_increment
                    xs.append(r * math.cos(theta))
                    ys.append(r * math.sin(theta))

                # Center them
                mx = sum(xs) / len(xs)
                my = sum(ys) / len(ys)
                cx = [x - mx for x in xs]
                cy = [y - my for y in ys]

                # 2x2 covariance terms
                Sxx = sum(x * x for x in cx)
                Syy = sum(y * y for y in cy)
                Sxy = sum(x * y for x, y in zip(cx, cy))

                # Principal direction (eigenvector of covariance with largest eigenvalue)
                # For 2x2, we can compute the direction angle directly:
                # tan(2*phi) = 2*Sxy / (Sxx - Syy)
                if (Sxx - Syy) == 0.0 and Sxy == 0.0:
                    # degenerate (all points identical)
                    wall_heading_rad = 0.0
                else:
                    wall_heading_rad = 0.5 * math.atan2(2.0 * Sxy, (Sxx - Syy))

                wall_heading_deg = (math.degrees(wall_heading_rad) + 180.0) % 180.0
                # self.get_logger().info(
                #     f"Wall direction environ: {wall_heading_deg:.1f}°"
                # )
                self.wall_heading_deg = wall_heading_deg

    def wrap_deg(self, angle_deg: float) -> float:
        """Wrap angle in degrees to (-180, 180]."""
        return (angle_deg + 180.0) % 360.0 - 180.0

    def wall_angle_controller(self, wall_angle_goal=270, distance_goal=1.0):
        command = Twist()
        distance_precision = 0.1
        angle_precision = 5

        e_theta_deg = self.wrap_deg(
            self.wall_min_angle - wall_angle_goal
        )  # implement wrap to (-180,180]
        distance_error = self.wall_min_range - distance_goal
        error = np.array([e_theta_deg, distance_error])

        kp1 = self.angular_speed * 10 / 360
        if e_theta_deg <= 20:
            kp1 = 0.01

        kp2 = 100
        kp4 = 1
        if abs(distance_error) < distance_precision:
            kp2 = 0.0
        kp = np.array([[-1.0, kp2], [0.0, kp4]], dtype=float)

        cmd = kp @ error
        command.angular.z = cmd[0]
        command.linear.x = cmd[1]

        if abs(e_theta_deg) < angle_precision:
            command.angular.z = 0.0
        # self.get_logger().info(
        #     f"Wall_heading_error: {e_theta_deg:.1f}°,  wall_angle: {self.wall_angle_deg:.1f}, CMD: {command.angular.z:.1f}"
        # )
        if abs(distance_error) < distance_precision:
            command.linear.x = 0.0
        # self.get_logger().info(f"Error: {error}, Command: {command}")

        self.get_logger().info(
            f"Error: theta:{error[0]:.1f}°, x:{error[1]:.1f}m, CMD: theta:{command.linear.x:.4f} r:{command.angular.z:.4f}"
        )

        return command

    def controller_state_machine(self) -> Twist:
        command_message = Twist()
        command_message = self.wall_angle_controller()

        command_message.linear.x += self.linear_speed

        return command_message

    def _on_shutdown(self):
        # Only attempt to publish if context is still valid
        if rclpy.ok():  # context still up
            ts = TwistStamped()
            ts.header.stamp = self.get_clock().now().to_msg()
            ts.header.frame_id = "base_link"
            ts.twist = Twist()  # zero twist to "stop"
            try:
                self.publisher.publish(ts)
                # Allow a short time to flush outbound message
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.05)
            except Exception as e:
                self.get_logger().warn(f"Failed to publish stop twist on shutdown: {e}")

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
        if rclpy.ok():
            rclpy.shutdown()
        controller.destroy_node()


if __name__ == "__main__":
    main()
