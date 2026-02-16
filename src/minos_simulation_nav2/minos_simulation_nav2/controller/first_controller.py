#!/usr/bin/env python3
import math
import sys
import termios
import tty
from time import time

# from asyncio.unix_events import SelectorEventLoop
from typing import Optional

import numpy as np
import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Twist,
    TwistStamped,
)
from nav_msgs.msg import Odometry
from rclpy.node import Node  # pyright: ignore[reportMissingImports]
from rclpy.qos import (  # pyright: ignore[reportMissingImports]
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan  # pyright: ignore[reportMissingImports]
from visualization_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Marker,
    MarkerArray,
)



def norm2(x, y):
    n = math.hypot(x, y)
    if n < 1e-9:
        return (0.0, 0.0)
    return (x / n, y / n)


class WallController(Node):
    node_instance: Optional["WallController"] = None

    def __init__(self):
        super().__init__("first_controller")
        WallController.node_instance = self
        self.declare_parameter("walls_topic", "/wall_lines")
        walls_topic = (
            self.get_parameter("walls_topic").get_parameter_value().string_value
        )

        self.declare_parameter("odom_topic", "/odometry/filtered")
        odom_topic = self.get_parameter("odom_topic").get_parameter_value().string_value
        
        self.declare_parameter("scan_topic", "/scan")
        scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value
        
        # Publisher
        self.publisher = self.create_publisher(TwistStamped, "/demo/cmd_vel", 1)

        self.linear_speed = 0.2  # m/s
        self.angular_speed = 0.6  # rad/s
        self.wall_min_angle = 0
        self.wall_min_range = 0.0
        self.wall_angle_deg = 0.0
        self.wall_heading_deg = 0.0
        # For d_e
        self.prev_e_theta_deg = 0.0
        self.prev_e_distance = 0.0
        self.prev_t = 0.0

        # Subscribers
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        #self.scan_sub = self.create_subscription(
        #    MarkerArray, walls_topic, self.walls_detection_callback, sensor_qos
        #)
        
        self.laser_scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, sensor_qos
        )
        self.right_side_empty = True
        self.ctrler_dist = [999,999,999]
        self.get_logger().info(f"Subscribed to LaserScan on: {walls_topic}")

        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self.odom_callback, sensor_qos
        )
        self.get_logger().info(f"Subscribed to odom filter on: {odom_topic}")

        self.odom = Odometry().pose.pose.position
        self.orientation = Odometry().pose.pose.position
        self.wall_info = {
            "p1": None,
            "p2": (0, 0),
            "c": None,
            "d": None,
            "text": None,
        }

        self.walls = {}  # wall_id -> {"p1","p2","c","d","text"}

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

    def odom_callback(self, msg: Odometry):
        self.odom = msg.pose.pose.position
        self.orientation = msg.pose.pose.orientation
        # print(self.odom)
        
    def quaternion_to_euler(self, quaternion):
        # Convert a quaternion (x, y, z, w) to Euler angles (roll, pitch, yaw)
        x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w

        # Roll (x-axis rotation)
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        
        # Pitch (y-axis rotation)
        pitch = math.asin(2.0 * (w * y - z * x))
        
        # Yaw (z-axis rotation)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

        return roll, pitch, yaw 
        
        
    def check_area_around_robot(self, msg_ranges, start_angle, end_angle):
    	distance = [1.523, 1.519, 1.515, 1.511, 1.508, 1.506, 1.504, 1.502, 1.501, 1.500, 1.500, 1.500, 1.501, 1.502, 1.504, 1.506, 1.508, 1.511, 1.515, 1.519, 1.523]
    	if start_angle > end_angle:
    	    focus_ranges = msg_ranges[start:] + msg_ranges[:end_angle]
    	else:
    	    focus_ranges = msg_ranges[start_angle:end_angle]
    	
    	num_scan = np.sum(np.array(focus_ranges)>np.array(distance[-len(focus_ranges):]))	
    	if num_scan == len(focus_ranges):
    	    self.right_side_empty = True
    	else:
            self.right_side_empty = False
    	
    
    def scan_callback(self, msg: LaserScan):
    	#self.check_area_around_robot(msg_ranges=msg.ranges, start_angle=270, end_angle=280)
    	for i, j in enumerate([305, 270, 235]):
    		if math.isfinite(msg.ranges[j]):
	    		self.ctrler_dist[i] = msg.ranges[j]
	    	else:
	    		self.ctrler_dist[i] = 5
    	self.get_logger().info(f"{self.ctrler_dist[0]:.2f}, {self.ctrler_dist[1]:.2f}, {self.ctrler_dist[2]:.2f}")
    	
    def walls_detection_callback(self, msg: MarkerArray):
        """
        Expected namespaces from the wall detector:
        - "wall_lines"      : LINE_STRIP with 2 points (p1, p2)
        - "wall_centroids"  : SPHERE pose.position -> centroid (cx, cy)
        - "wall_dirs"       : ARROW with 2 points start->end (direction)
        - "wall_text"       : TEXT_VIEW_FACING mk.text
        - "wall_dist"       : SPHERE pose.position.z = dist_signed
        """

        # 1) If detector sends DELETEALL, clear cached walls so you don't keep ghost data
        for mk in msg.markers:
            if mk.action == Marker.DELETEALL:
                self.walls.clear()
                break

        # 2) Parse markers
        for mk in msg.markers:
            if mk.action == Marker.DELETEALL:
                continue

            wall_id = mk.id
            ns = mk.ns

            w = self.walls.setdefault(
                wall_id,
                {
                    "p1": None,
                    "p2": None,
                    "c": None,
                    "d": None,
                    "text": None,
                    "dist_signed": None,
                    "angle_deg": None,  # computed from d
                },
            )

            # ---- 1) LINE_STRIP endpoints ----
            if ns == "wall_lines":
                if len(mk.points) >= 2:
                    p1, p2 = mk.points[0], mk.points[1]
                    w["p1"] = (p1.x, p1.y)
                    w["p2"] = (p2.x, p2.y)

            # ---- 2) centroid (pose.position) ----
            elif ns == "wall_centroids":
                c = mk.pose.position
                w["c"] = (c.x, c.y)

            # ---- 3) direction arrow (2 points start->end) ----
            elif ns == "wall_dirs":
                if len(mk.points) >= 2:
                    s, e = mk.points[0], mk.points[1]
                    dx = e.x - s.x
                    dy = e.y - s.y

                    dx, dy = norm2(dx, dy)

                    # Stabilize direction (avoid 180° flips): enforce dx >= 0
                    if dx < 0.0:
                        dx, dy = -dx, -dy

                    w["d"] = (dx, dy)

                    # Angle wall direction vs robot forward (+x) in degrees
                    # (signed, so + = left, - = right)
                    w["angle_deg"] = math.degrees(math.atan2(dy, dx))

            # ---- 4) text ----
            elif ns == "wall_text":
                w["text"] = mk.text

            # ---- 5) dist_signed encoded in pose.position.z ----
            elif ns == "wall_dist":
                w["dist_signed"] = mk.pose.position.z

        # 3) Print only complete walls (all fields available)
        for wid, data in self.walls.items():
            if (
                data["p1"] is not None
                and data["p2"] is not None
                and data["c"] is not None
                and data["d"] is not None
                and data["dist_signed"] is not None
            ):
                x1, y1 = data["p1"]
                x2, y2 = data["p2"]
                cx, cy = data["c"]
                dx, dy = data["d"]
                dist = data["dist_signed"]
                ang = data["angle_deg"]

                # self.get_logger().info(
                #     f"[wall {wid}] "
                #     f"p1=({x1:.2f},{y1:.2f}) p2=({x2:.2f},{y2:.2f}) "
                #     f"c=({cx:.2f},{cy:.2f}) d=({dx:.2f},{dy:.2f}) "
                #     f"dist_signed={dist:.2f}m angle={ang:+.1f}deg"
                # )
        self.walls = dict(
            sorted(self.walls.items(), key=lambda item: item[1]["dist_signed"])
        )
        closest_wall = list(self.walls.items())[0]

        # closest_wall is now a tuple: (0, {'p1': ..., 'dist_signed': ...})
        self.wall_id = closest_wall[0]
        self.wall_info = closest_wall[1]

    def wrap_deg(self, angle_deg: float) -> float:
        """Wrap angle in degrees to (-180, 180]."""
        return (angle_deg + 180.0) % 360.0 - 180.0

    def wall_angle_controller(self, wall_angle_goal=0, distance_goal=1.0):
        if not self.walls:
            return Twist()

        # print(
        #     f"ID: {self.wall_id}, dist_signed={self.wall_info['dist_signed']}, angle_deg={self.wall_info['angle_deg']}"
        # )

        self.wall_angle_deg = self.wall_info["angle_deg"]
        self.wall_min_range = self.wall_info["dist_signed"]

        command = Twist()
        distance_precision = 0.1
        angle_precision = 5

        t_now = self.get_clock().now().nanoseconds * 1e-9

        e_theta_deg = self.wrap_deg(
            self.wall_angle_deg - wall_angle_goal
        )  # implement wrap to (-180,180]
        e_distance = self.wall_min_range - distance_goal
        error = np.array([e_theta_deg, e_distance])

        dt = t_now - self.prev_t
        d_e_theta_deg = (e_theta_deg - self.prev_e_theta_deg) / dt
        d_e_distance = (e_distance - self.prev_e_distance) / dt
        d_error = np.array([d_e_theta_deg, d_e_distance])

        self.prev_e_theta_deg = e_theta_deg
        self.prev_e_distance = e_distance
        self.prev_t = t_now

        kp1 = self.angular_speed * 8 / 180
        # if e_theta_deg <= 20:
        #     kp1 = 0.01

        kp2 = self.angular_speed * 2.4 / distance_goal
        kp4 = self.linear_speed / distance_goal
        # if abs(e_distance) < distance_precision:
        #     kp2 = 0.0
        kp = np.array([[-kp1, kp2], [0.0, 0.0]], dtype=float)
        kd = np.array([[0.0, 0.0], [0.0, 0.0]], dtype=float)

        cmd = kp @ error + kd @ d_error
        command.angular.z = cmd[0]
        command.linear.x = cmd[1]

        # if abs(e_theta_deg) < angle_precision:
        #     command.angular.z = 0.0
        # # self.get_logger().info(
        # #     f"Wall_heading_error: {e_theta_deg:.1f}°,  wall_angle: {self.wall_angle_deg:.1f}, CMD: {command.angular.z:.1f}"
        # # )
        # if abs(e_distance) < distance_precision:
        #     command.linear.x = 0.0
        # self.get_logger().info(f"Error: {error}, Command: {command}")

        # self.get_logger().info(f"Error: theta:{error[0]:.1f}°|||x:{error[1]:.1f}m")
        # self.get_logger().info(f"Time: {t_now};; Dt: {dt}")

        return command

    def controller_state_machine(self) -> Twist:
        #dst = np.sqrt(self.odom.x**2 + self.odom.y**2)
        #wall_point_norm = np.sqrt(
        #    self.wall_info["p2"][0] ** 2 + self.wall_info["p2"][1] ** 2
        #)

        command_message = Twist()
        distance_goal = 1
        

        if (
            self.ctrler_dist[0] < 1.7 or self.ctrler_dist[1] < 1.7 or self.ctrler_dist[2] < 1.7
        ):
            #self.get_logger().info("End of wall")
            wall_dist_Err = self.ctrler_dist[1]-distance_goal
            command_message.angular.z = self.angular_speed*5*(self.ctrler_dist[0]-self.ctrler_dist[2])
            command_message.linear.x = self.linear_speed/2
        else:
            #self.get_logger().info("No walls detected")
            command_message.linear.x = self.linear_speed
        #else:
        #    self.get_logger().info(f"Follow wall: {self.wall_id}")

       #     command_message = self.wall_angle_controller(
       #         wall_angle_goal=0, distance_goal=distance_goal
       #     )
       #     command_message.linear.x = self.linear_speed

            # print(self.wall_info["p2"])

        return command_message

    def destroy_node(self):
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    controller = WallController()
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
