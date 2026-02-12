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
from builtin_interfaces.msg import Duration  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Point,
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
from visualization_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Marker,
    MarkerArray,
)


class WallDetector(Node):
    node_instance: Optional["WallDetector"] = None

    def __init__(self):
        super().__init__("first_controller")
        WallDetector.node_instance = self
        self.declare_parameter("scan_topic", "/scan")
        scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value

        # Publisher
        self.cluster_markers_pub = self.create_publisher(
            MarkerArray, "/cluster_walls", 10
        )

        self.wall_lines_pub = self.create_publisher(MarkerArray, "/wall_lines", 10)

        self.palette = [
            (1.0, 0.0, 0.0),  # red
            (0.0, 1.0, 0.0),  # green
            (0.0, 0.0, 1.0),  # blue
            (1.0, 1.0, 0.0),  # yellow
            (1.0, 0.0, 1.0),  # magenta
            (0.0, 1.0, 1.0),  # cyan
            (1.0, 0.5, 0.0),  # orange
        ]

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

        # Prepare terminal in raw mode (no Enter needed)
        try:
            self.settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        except Exception as e:
            self.get_logger().warn(
                f"Terminal raw mode not available: {e}. "
                "Run this node in a regular terminal, not inside a backgrounded launch."
            )

        self.get_logger().info("Walls detectors started.")

    # MERCI CHAT GPT POUR CES MERVEUILLESUSE METHODE

    def publish_wall_lines(self, line_segments, header):
        arr = MarkerArray()

        # Clear old markers
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        arrow_len = 0.40  # meters (tune)

        for line_id, (x1, y1), (x2, y2), (cx, cy), (dx, dy) in line_segments:
            # --------- 1) Fitted line segment ----------
            m = Marker()
            m.header = header
            m.ns = "wall_lines"
            m.id = int(line_id)
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.06

            r, g, b = self.palette[int(line_id) % len(self.palette)]
            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 1.0
            m.lifetime = Duration(sec=0, nanosec=int(2e8))

            m.points.append(Point(x=float(x1), y=float(y1), z=0.0))
            m.points.append(Point(x=float(x2), y=float(y2), z=0.0))
            arr.markers.append(m)

            # --------- 2) Centroid marker (c) ----------
            cmark = Marker()
            cmark.header = header
            cmark.ns = "wall_centroids"
            cmark.id = int(line_id)
            cmark.type = Marker.SPHERE
            cmark.action = Marker.ADD
            cmark.pose.position = Point(x=float(cx), y=float(cy), z=0.0)
            cmark.scale.x = 0.10
            cmark.scale.y = 0.10
            cmark.scale.z = 0.10
            cmark.color.r = r
            cmark.color.g = g
            cmark.color.b = b
            cmark.color.a = 1.0
            cmark.lifetime = Duration(sec=0, nanosec=int(2e8))
            arr.markers.append(cmark)

            # --------- 3) Direction marker (d) ----------
            # Arrow from centroid to centroid + d * arrow_len
            amark = Marker()
            amark.header = header
            amark.ns = "wall_dirs"
            amark.id = int(line_id)
            amark.type = Marker.ARROW
            amark.action = Marker.ADD

            amark.scale.x = 0.03  # shaft diameter
            amark.scale.y = 0.06  # head diameter
            amark.scale.z = 0.10  # head length

            amark.color.r = r
            amark.color.g = g
            amark.color.b = b
            amark.color.a = 1.0
            amark.lifetime = Duration(sec=0, nanosec=int(2e8))

            p_start = Point(x=float(cx), y=float(cy), z=0.0)
            p_end = Point(
                x=float(cx + dx * arrow_len), y=float(cy + dy * arrow_len), z=0.0
            )
            amark.points.append(p_start)
            amark.points.append(p_end)
            arr.markers.append(amark)

            # --------- 4) Optional: text label with c and d ----------
            tmark = Marker()
            tmark.header = header
            tmark.ns = "wall_text"
            tmark.id = int(line_id)
            tmark.type = Marker.TEXT_VIEW_FACING
            tmark.action = Marker.ADD
            tmark.pose.position = Point(x=float(cx), y=float(cy), z=0.25)
            tmark.scale.z = 0.12  # text height
            tmark.color.r = 1.0
            tmark.color.g = 1.0
            tmark.color.b = 1.0
            tmark.color.a = 1.0
            tmark.text = f"id:{line_id} c=({cx:.2f},{cy:.2f}) d=({dx:.2f},{dy:.2f})"
            tmark.lifetime = Duration(sec=0, nanosec=int(2e8))
            arr.markers.append(tmark)

        self.wall_lines_pub.publish(arr)

    def publish_cluster_walls(self, clusters, header):
        arr = MarkerArray()

        # Clear previous markers to avoid "ghost" clusters staying in RViz
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for cid, c in enumerate(clusters):
            m = Marker()
            m.header = header
            m.ns = "clusters"
            m.id = cid
            m.action = Marker.ADD

            # Choose how to draw clusters:
            # - POINTS: shows individual points
            # - LINE_STRIP: draws connected line (often looks better for walls)
            m.type = Marker.LINE_STRIP  # or Marker.POINTS

            # Sizes:
            if m.type == Marker.POINTS:
                m.scale.x = 0.05
                m.scale.y = 0.05
            else:
                m.scale.x = 0.03  # line width

            r, g, b = self.palette[cid % len(self.palette)]
            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 1.0

            # Optional: auto-expire markers if node stops publishing
            m.lifetime = Duration(sec=0, nanosec=int(2e8))  # 0.2s

            for x, y in c:
                p = Point()
                p.x = float(x)
                p.y = float(y)
                p.z = 0.0
                m.points.append(p)

            arr.markers.append(m)

        self.cluster_markers_pub.publish(arr)

    def split_on_corner(self, points_xy, angle_thresh_deg=60):
        pts = np.asarray(points_xy, dtype=np.float64)
        if len(pts) < 6:
            return [points_xy]

        splits = [0]
        for i in range(2, len(pts) - 2):
            v1 = pts[i] - pts[i - 2]
            v2 = pts[i + 2] - pts[i]
            n1 = np.linalg.norm(v1)
            n2 = np.linalg.norm(v2)
            if n1 < 1e-6 or n2 < 1e-6:
                continue
            cosang = np.dot(v1, v2) / (n1 * n2)
            cosang = np.clip(cosang, -1, 1)
            ang = math.degrees(math.acos(cosang))
            if ang > angle_thresh_deg:
                splits.append(i)

        splits.append(len(pts))

        out = []
        for a, b in zip(splits[:-1], splits[1:]):
            seg = pts[a:b].tolist()
            if len(seg) >= 5:
                out.append(seg)
        return out if out else [points_xy]

    def fit_line_tls(self, points_xy):
        """Fit line with Total Least Squares (PCA). Returns centroid, direction, rmse, linearity."""
        P = np.asarray(points_xy, dtype=np.float64)  # (N,2)
        c = P.mean(axis=0)
        Q = P - c

        # covariance
        cov = (Q.T @ Q) / max(len(P) - 1, 1)
        eigvals, eigvecs = np.linalg.eigh(cov)

        # direction = eigenvector with largest eigenvalue
        direction = eigvecs[:, np.argmax(eigvals)]
        direction = direction / (np.linalg.norm(direction) + 1e-12)

        # distance to line = projection on perpendicular
        perp = np.array([-direction[1], direction[0]])
        dists = np.abs(Q @ perp)
        rmse = float(np.sqrt(np.mean(dists**2)))

        linearity = float(eigvals.max() / max(eigvals.min(), 1e-9))
        return c, direction, rmse, linearity

    def segment_endpoints(self, points_xy, centroid, direction):
        """Compute finite endpoints of the fitted line over the support of points."""
        P = np.asarray(points_xy, dtype=np.float64)
        t = (P - centroid) @ direction  # scalar projections
        tmin, tmax = float(t.min()), float(t.max())

        p1 = centroid + tmin * direction
        p2 = centroid + tmax * direction
        length = tmax - tmin
        return p1, p2, length

    def scan_callback(self, msg: LaserScan):
        min_r = math.inf
        min_i = -1

        valid_points = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue

            theta_rad = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(theta_rad)
            y = r * math.sin(theta_rad)
            valid_points.append((x, y))

        if not valid_points:
            return

        # self.get_logger().info(
        #     f"ranges={len(msg.ranges)} "
        #     f"angle_min={math.degrees(msg.angle_min):.1f}deg "
        #     f"angle_max={math.degrees(msg.angle_max):.1f}deg "
        #     f"inc={math.degrees(msg.angle_increment):.3f}deg"
        # )
        # print(len(valid_points))
        r_prev = 0
        clusters = []
        current = [valid_points[0]]
        for i in range(1, len(valid_points)):
            step = np.linalg.norm(
                np.array(valid_points[i]) - np.array(valid_points[i - 1])
            )
            r_prev = step
            if step > 0.2:
                clusters.append(current)
                current = [valid_points[i]]
            else:
                current.append(valid_points[i])
        clusters.append(current)

        min_pts = 7
        clusters = [c for c in clusters if len(c) >= min_pts]

        # self.get_logger().info(f"clusters: {clusters}, Len: {len(clusters)}")
        # self.get_logger().info(f"CMB CLUSTERS: {len(clusters)}")
        # self.get_logger().info(
        #     f"Len cluster 0: {len(clusters[0])}, CMB clusters: {len(clusters)}"
        # )

        # Divise les segment en "angle droit"
        walls = []
        for cluster in clusters:
            walls.extend(self.split_on_corner(cluster))

        self.publish_cluster_walls(walls, msg.header)

        # thresholds: tune these
        line_segments = []

        # thresholds: tune these
        min_len = 0.20
        max_rmse = 0.06
        min_linearity = 15.0

        for wid, seg in enumerate(walls):
            if len(seg) < 6:
                continue

            c, d, rmse, lin = self.fit_line_tls(seg)
            p1, p2, length = self.segment_endpoints(seg, c, d)

            if length < min_len:
                continue
            if rmse > max_rmse:
                continue
            if lin < min_linearity:
                continue

            line_segments.append((wid, (p1[0], p1[1]), (p2[0], p2[1]), c, d))

        self.publish_wall_lines(line_segments, msg.header)

    def destroy_node(self):
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    detector = WallDetector()
    try:
        rclpy.spin(detector)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        detector.destroy_node()


if __name__ == "__main__":
    main()
