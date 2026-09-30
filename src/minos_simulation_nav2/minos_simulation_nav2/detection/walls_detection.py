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

from scipy import signal 


class filtreDonnees():
    def __init__(self, Fe, Fc, delai, NB_moteur):
        """
        Description
        -----------
        Cette classe permet d'enregistrer les valeurs d'angles calculées par la caméra et de les filtrer avant de les envoyer à l'Arduino.
        3 choix de filtre :
            - Une moyenne mobile
            - Un FIR passe-bas
            - Un IIR passe-bas de type Butterworth (le meilleur selon nos test)
        Pour choisir le filtre à appliquer, appeler la méthode appropriée (dans le main/autre bout de code) avant d'envoyer les données
        
        Parameters
        ----------
        Fe : int
            Fréquence d'échantillonnage.
        Fc : int
            Fréquence de coupure des filtres.
        delai : int
            Ordre de la moyenne mobile.
        NB_moteur : itn
            Nombre de moteur sur le robot (comprend le moteur de la main. Cependant, les valeurs d'angle de la main ne sont pas filtrées).

        Returns
        -------
        None.

        """
        
        self.lag = delai # Nombre de données utilisées dans la moyenne mobile
        self.nb_moteur = NB_moteur
        self.last_RII = []
        self.val_angles = [[] for _ in range(NB_moteur)]  # Initialisation avec des sous-listes vides pour chaque moteur
        self.val_moy = [[] for _ in range(NB_moteur)]      # Idem pour les moyennes mobiles
        self.filt_RIF = [[] for _ in range(NB_moteur)]     # Idem pour les angles filtrés par FIR
        self.filt_RII = [[] for _ in range(NB_moteur)]     # Idem pour les angles filtrés par IIR

        
        self.ordre = 1 # filtre RIF/RII ordre 4
        self.fc = Fc # fréquence de coupure = 2 Hz
        self.fe = Fe # fréquence d'échantillonnage
        self.te = 1/self.fe # période d'échantillonnage
        self.b_RIF = signal.firwin(self.ordre, self.fc, fs=self.fe) # Coefficients du filtre RIF
        self.b_RII, self.a_RII = signal.butter(self.ordre, self.fc, 'low', False, 'ba', fs=self.fe) # Coefficient du filtre RII
        
        
    """============================================================================"""   

     
    def setData(self, IN):
        """
        Description
        ----------
        Enregistre toutes les valeurs d'angle calculées par la caméra
        
        Parameters
        ----------
        IN1 : int
            Valeur de l'angle calculé par la caméra du moteur 1.
        IN2 : int
            Valeur de l'angle calculé par la caméra du moteur 2.
        IN3 : int
            Valeur de l'angle calculé par la caméra du moteur 3.
        IN4 : int
            Valeur de l'angle calculé par la caméra du moteur 4.

        Returns
        -------
        None.

        """
        
        for ii in range(self.nb_moteur):
            self.val_angles[ii].append(IN[ii])
 
    
    """============================================================================"""   
    
    
    def moy(self):
        """
        Desciption
        ----------
        Calcul la moyenne mobile sur les self.lag données

        Returns
        -------
        None.

        """
       # for ii in range(self.nb_moteur-1):
        ii = 3
        if len(self.val_angles[ii]) >= self.lag: # S'il y a assez de données enregistrées, on peut calculer la moyenne. Sinon, on passe la dernière mesure d'angle
            moy = (np.mean(self.val_angles[ii][-self.lag:])) 
        else:
            moy = (self.val_angles[ii][-1])
            
        self.val_moy[ii].append(round(moy))


    """============================================================================"""   
    
    
    def filtreRIF(self):
        """
        Description
        ----------
        Applique un filtre RIF aux valeurs d'angle lus

        Returns
        -------
        None.

        """

        for ii in range(self.nb_moteur-1):
            out = 0
            if len(self.val_angles[ii]) >= len(self.b_RIF): # S'il y a assez de valeurs d'angle qui ont été lues applique le filtre. Sinon, on passe la dernière mesure d'angle
                for jj in range(len(self.b_RIF)):
                    out += self.b_RIF[jj]*self.val_angles[ii][-1-jj]
            else:
                out = self.val_angles[ii][-1]
            self.filt_RIF[ii].append(out)
    
    
    """============================================================================"""   
    
    
    def calculRII(self, x, y):
        """
        Description
        -----------
        Calcul pour le filtre RII. Basé sur une équation de différente

        Parameters
        ----------
        x : liste de int/float
            Valeurs d'angle non filtrés.
        y : liste de int
            Valeurs d'angle déjà filtrés par le RII (rétroaction).

        Returns
        -------
        int
            Angle filtré (retourne une seule valeur).

        """
        out = 0
        
        # Application du filtre (cas général)
        if (len(y) >= len(self.b_RII)-1):
            for ii in range(len(self.b_RII)):
                out += self.b_RII[ii]*x[-1-ii]
            for ii in range(1,len(self.a_RII)):
                out -= self.a_RII[ii]*y[-ii]  
        
        # Cas d'application dans les cas où la rétroaction n'est pas encore assez grande
        elif (len(y) == 0):
            out = self.b_RII[0]*x[-1]
            
        elif (len(y) == 1):
            out = self.b_RII[0]*x[-1] + self.b_RII[1]*x[-2] - self.a_RII[1]*y[-1]
            
        return out
    

    """============================================================================"""  
    
                
    def filtreRII(self):
        """
        Description
        -----------
        Applique un filtre RII aux valeurs d'angle lus

        Returns
        -------
        None.

        """
        for ii in range(self.nb_moteur-1):
            self.last_RII.append(self.calculRII(self.val_angles[ii], self.filt_RII[ii]))
            self.filt_RII[ii].append(self.last_RII[-1])
            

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
        self.cluster_arr_markers_pub = self.create_publisher(
            MarkerArray, "/cluster", 10
        )
        self.wall_lines_pub = self.create_publisher(MarkerArray, "/wall_lines", 10)
        # self.create_timer(1, self.publish_wall_lines)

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

        self.line_segments = []

        self.line_segments.append(
            (
                0,
                (0, 0),
                (0, 0),
                (0, 0),
                (0, 0),
                abs(0),
                0,
            )
        )
        self.wall_header = Marker().header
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
        self.line_segments = []
        self.line_segments.append((0,(0,0),(0,0),(0,0),(0,0),0,0))
        self.wall_header = Marker().header
        



    # MERCI CHAT GPT POUR CES MERVEUILLESUSE METHODE

    def wall_angle_to_robot_deg(self, d, signed=True):
        """
        Stable wall orientation angle relative to robot +X axis.
        Invariant to wall direction sign: d and -d produce the same result.

        signed=True  -> [-90, +90] deg
        signed=False -> [0, 90] deg
        """
        dx, dy = float(d[0]), float(d[1])
        n = math.hypot(dx, dy)
        if n < 1e-12:
            return 0.0
        dx, dy = dx / n, dy / n

        # Raw angle in robot frame [-180, +180]
        ang = math.degrees(math.atan2(dy, dx))

        # Fold angle to [-90, +90] so d and -d match (remove 180° ambiguity)
        # ang = ((ang + 90.0) % 180.0) - 90.0

        return ang if signed else abs(ang)

    def publish_wall_lines(self, line_segments, header):
        # line_segments = self.line_segments
        # header = self.wall_header
        arr = MarkerArray()

        # Clear old markers
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        arrow_len = 0.50  # meters (tune)

        for line_id, (x1, y1), (x2, y2), (cx, cy), (
            dx,
            dy,
        ), dist_signed, angle_deg in line_segments:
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
            m.lifetime = Duration(sec=0, nanosec=0)  # forever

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
            cmark.lifetime = m.lifetime
            arr.markers.append(cmark)

            # --------- 3) Direction marker (d) ----------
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
            amark.lifetime = m.lifetime

            p_start = Point(x=float(cx), y=float(cy), z=0.0)
            p_end = Point(
                x=float(cx + dx * arrow_len), y=float(cy + dy * arrow_len), z=0.0
            )
            amark.points.append(p_start)
            amark.points.append(p_end)
            arr.markers.append(amark)

            # --------- 4) Text label (includes dist_signed) ----------
            tmark = Marker()
            tmark.header = header
            tmark.ns = "wall_text"
            tmark.id = int(line_id)
            tmark.type = Marker.TEXT_VIEW_FACING
            tmark.action = Marker.ADD
            tmark.pose.position = Point(x=float(cx), y=float(cy), z=0.25)
            tmark.scale.z = 0.12
            tmark.color.r = 1.0
            tmark.color.g = 1.0
            tmark.color.b = 1.0
            tmark.color.a = 1.0
            tmark.text = (
                f"id:{line_id} dist={dist_signed:.2f}m "
                f"angle={angle_deg:+.1f}deg "
                f"c=({cx:.2f},{cy:.2f}) d=({dx:.2f},{dy:.2f})"
            )
            tmark.lifetime = m.lifetime
            arr.markers.append(tmark)

            # --------- 5) Machine-friendly distance marker ----------
            dmark = Marker()
            dmark.header = header
            dmark.ns = "wall_dist"
            dmark.id = int(line_id)
            dmark.type = Marker.SPHERE
            dmark.action = Marker.ADD
            dmark.pose.position = Point(x=float(cx), y=float(cy), z=float(dist_signed))
            dmark.scale.x = 0.01
            dmark.scale.y = 0.01
            dmark.scale.z = 0.01
            dmark.color.a = 0.0  # invisible
            dmark.lifetime = m.lifetime
            arr.markers.append(dmark)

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
            m.lifetime = m.lifetime  # 0.2s

            for x, y in c:
                p = Point()
                p.x = float(x)
                p.y = float(y)
                p.z = 0.0
                m.points.append(p)

            arr.markers.append(m)

        self.cluster_markers_pub.publish(arr)

    def publish_cluster(self, clusters, header):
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
            m.lifetime = m.lifetime  # 0.2s

            for x, y in c:
                p = Point()
                p.x = float(x)
                p.y = float(y)
                p.z = 0.0
                m.points.append(p)

            arr.markers.append(m)

        self.cluster_arr_markers_pub.publish(arr)

    def split_on_corner(
        self, points_xy, angle_thresh_deg=50, k=4, min_seg_pts=10, min_gap_pts=5
    ):
        pts = np.asarray(points_xy, dtype=np.float64)

        # Need at least i-k and i+k plus a bit of room
        if len(pts) < 2 * k + 2:
            return [points_xy]

        splits = [0]
        last_added = 0

        for i in range(k, len(pts) - k):
            v1 = pts[i] - pts[i - k]
            v2 = pts[i + k] - pts[i]

            n1 = np.linalg.norm(v1)
            n2 = np.linalg.norm(v2)
            if n1 < 1e-6 or n2 < 1e-6:
                continue

            dot = float(np.dot(v1, v2))
            cross = float(v1[0] * v2[1] - v1[1] * v2[0])  # z-component of 2D cross
            ang_signed = math.degrees(math.atan2(cross, dot))  # [-180, 180]
            ang_360 = (ang_signed + 360.0) % 360.0  # [0, 360)
            turn = min(ang_360, 360.0 - ang_360)  # [0..180]

            if turn > angle_thresh_deg:
                # optional: avoid adding lots of splits around the same corner
                if i - last_added >= min_gap_pts:
                    splits.append(i)
                    last_added = i

        splits.append(len(pts))

        # Ensure sorted unique indices
        splits = sorted(set(splits))

        # Build segments
        out = []
        for a, b in zip(splits[:-1], splits[1:]):
            seg = pts[a:b].tolist()
            if len(seg) >= min_seg_pts:
                out.append(seg)

        # If everything got filtered out, return the original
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

        if direction[0] < 0:
            direction = -direction

        # distance to line = projection on perpendicular
        perp = np.array([-direction[1], direction[0]])
        dists = np.abs(Q @ perp)
        rmse = float(np.sqrt(np.mean(dists**2)))

        linearity = float(eigvals.max() / max(eigvals.min(), 1e-9))
        return c, direction, rmse, linearity

    def segment_endpoints(self, points_xy, centroid, direction, robot_xy=(0.0, 0.0)):
        """
        Compute finite endpoints of the fitted line over the support of points.
        Also returns the signed perpendicular distance from robot to the infinite line
        and the closest point on the line to the robot (foot point).
        """
        P = np.asarray(points_xy, dtype=np.float64)
        c = np.asarray(centroid, dtype=np.float64)
        d = np.asarray(direction, dtype=np.float64)
        d = d / (np.linalg.norm(d) + 1e-12)  # ensure unit

        # Endpoints along the line
        t = (P - c) @ d
        tmin, tmax = float(t.min()), float(t.max())
        p1 = c + tmin * d
        p2 = c + tmax * d
        length = tmax - tmin

        # Unit normal to the line
        n = np.array([-d[1], d[0]], dtype=np.float64)

        # Robot position in same frame as points
        r = np.array(robot_xy, dtype=np.float64)

        # Signed perpendicular distance from robot to infinite line
        dist_signed = float((c - r) @ n)
        dist = abs(dist_signed)

        # Closest point on infinite line to robot (foot point)
        # Projection of (r - c) onto direction
        t0 = float((r - c) @ d)
        foot = c + t0 * d  # point on line closest to robot

        return p1, p2, length, dist_signed, foot
    
    def scan_callback(self, msg: LaserScan):
        #filt = filtreDonnees(3.4, 1.5, 10, len(msg.ranges))
        #filt.setData(msg.ranges)
        #filt.filtreRII()
        
        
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
        clusters = []
        current = [valid_points[0]]
        for i in range(1, len(valid_points)):
            step = np.linalg.norm(
                np.array(valid_points[i]) - np.array(valid_points[i - 1])
            )
            if step > 0.3:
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
            walls.extend(self.split_on_corner(cluster))  # Cause probleme

        self.publish_cluster_walls(walls, msg.header)

        # self.publish_cluster(clusters, msg.header)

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
            p1, p2, length, dist_signed, foot = self.segment_endpoints(
                seg, c, d, robot_xy=(0.0, 0.0)
            )

            if length < min_len:
                continue
            if rmse > max_rmse:
                continue
            if lin < min_linearity:
                continue

            nx, ny = -d[1], d[0]

            # signed distance from robot (0,0) to infinite line through centroid
            dist_signed = c[0] * nx + c[1] * ny

            # if distance is negative, flip direction so it's consistent
            if dist_signed < 0.0:
                d = -d
                nx, ny = -nx, -ny
                dist_signed = -dist_signed

            angle_deg = self.wall_angle_to_robot_deg(d, signed=True)

            line_segments.append(
                (
                    wid,
                    (p1[0], p1[1]),
                    (p2[0], p2[1]),
                    (c[0], c[1]),
                    (d[0], d[1]),
                    abs(dist_signed),
                    angle_deg,
                )
            )
        self.line_segments = line_segments
        self.wall_header = msg.header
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
