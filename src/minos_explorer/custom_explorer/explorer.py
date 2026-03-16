import math
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quat(q):
    """Convert a geometry_msgs Quaternion to yaw (rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class ExplorerNode(Node):
    def __init__(self):
        super().__init__("explorer")
        self.get_logger().info("Explorer node started")

        # --- Parameters / tunables ---
        self.frontier_occ_threshold = 50
        self.goal_offset_candidates_m = [1.2, 1.0, 0.8, 0.6, 0.4]
        self.min_cluster_size = 5
        self.min_goal_distance_m = 0.5
        self.clearance_radius_m = 0.18
        self.clearance_search_radius_m = 0.60
        self.failed_goal_radius_m = 0.80
        self.failed_goal_ttl_s = 120.0
        self.progress_epsilon_m = 0.08
        self.goal_reached_margin_m = 0.35
        self.no_progress_limit = 3  # explore ticks with no progress before cancel/replan

        # --- ROS interfaces ---
        self.map_sub = self.create_subscription(
            OccupancyGrid, "/map", self.map_callback, 10
        )
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- State ---
        self.map_data = None
        self.map_received_once = False
        self.robot_position = None  # (x, y) in map frame
        self.robot_yaw = 0.0

        self.goal = None  # (x, y)
        self.goal_cluster_center = None  # representative frontier point in world coords
        self.in_prog = False
        self.current_goal_handle = None
        self.last_progress_pose = None
        self.no_progress_ticks = 0

        # Temporary blacklist for failed / already-used goals.
        # Each entry is {"x": float, "y": float, "until": monotonic_time}
        self.failed_goals = []

        # --- Timers ---
        self.timer = self.create_timer(3.0, self.explore)
        self.pose_timer = self.create_timer(0.1, self.get_pose)

    # ---------------------------------------------------------------------
    # Core ROS callbacks
    # ---------------------------------------------------------------------
    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            yaw = yaw_from_quat(t.transform.rotation)
            self.robot_position = (x, y)
            self.robot_yaw = yaw
        except TransformException as ex:
            self.get_logger().debug(f"TF not ready: {ex}")

    def map_callback(self, msg):
        self.map_data = msg
        if not self.map_received_once:
            self.get_logger().info("Map received")
            self.map_received_once = True

    # ---------------------------------------------------------------------
    # Coordinate helpers
    # ---------------------------------------------------------------------
    def grid_to_world(self, r, c):
        x = c * self.map_data.info.resolution + self.map_data.info.origin.position.x
        y = r * self.map_data.info.resolution + self.map_data.info.origin.position.y
        return x, y

    def world_to_grid(self, x, y):
        c = int((x - self.map_data.info.origin.position.x) / self.map_data.info.resolution)
        r = int((y - self.map_data.info.origin.position.y) / self.map_data.info.resolution)
        return r, c

    @staticmethod
    def in_bounds(r, c, rows, cols):
        return 0 <= r < rows and 0 <= c < cols

    @staticmethod
    def euclidean(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    # ---------------------------------------------------------------------
    # Frontier extraction / clustering
    # ---------------------------------------------------------------------
    def find_frontiers(self, map_array):
        """
        Frontier = free cell adjacent to at least one unknown cell,
        while not being adjacent to occupied cells.
        """
        frontiers = []
        rows, cols = map_array.shape

        for r in range(1, rows - 1):
            for c in range(1, cols - 1):
                if map_array[r, c] != 0:
                    continue

                neighbors = map_array[r - 1 : r + 2, c - 1 : c + 2]
                has_unknown = np.any(neighbors == -1)
                has_occupied = np.any(neighbors >= self.frontier_occ_threshold)

                if has_unknown and not has_occupied:
                    frontiers.append((r, c))

        return frontiers

    def cluster_frontiers(self, frontiers):
        frontier_set = set(frontiers)
        clusters = []

        while frontier_set:
            seed = frontier_set.pop()
            queue = deque([seed])
            cluster = [seed]

            while queue:
                r, c = queue.popleft()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        nbr = (r + dr, c + dc)
                        if nbr in frontier_set:
                            frontier_set.remove(nbr)
                            queue.append(nbr)
                            cluster.append(nbr)

            clusters.append(cluster)

        return clusters

    # ---------------------------------------------------------------------
    # Goal safety / blacklist
    # ---------------------------------------------------------------------
    def prune_failed_goals(self):
        now = time.monotonic()
        self.failed_goals = [g for g in self.failed_goals if g["until"] > now]

    def add_failed_goal(self, x, y):
        self.failed_goals.append(
            {"x": x, "y": y, "until": time.monotonic() + self.failed_goal_ttl_s}
        )

    def is_blacklisted(self, x, y):
        self.prune_failed_goals()
        for g in self.failed_goals:
            if math.hypot(x - g["x"], y - g["y"]) <= self.failed_goal_radius_m:
                return True
        return False

    def local_clearance_ok(self, map_array, r, c):
        rows, cols = map_array.shape
        radius_cells = max(1, int(self.clearance_radius_m / self.map_data.info.resolution))

        r0 = max(0, r - radius_cells)
        r1 = min(rows, r + radius_cells + 1)
        c0 = max(0, c - radius_cells)
        c1 = min(cols, c + radius_cells + 1)
        patch = map_array[r0:r1, c0:c1]

        # Reject only if obstacles are too close.
        if np.any(patch >= self.frontier_occ_threshold):
            return False

        return True

    def estimate_clearance(self, map_array, r, c):
        """Estimate nearest occupied distance in meters, capped to a max radius."""
        rows, cols = map_array.shape
        max_radius_cells = max(
            1, int(self.clearance_search_radius_m / self.map_data.info.resolution)
        )
        best = max_radius_cells + 1

        for rr in range(max(0, r - max_radius_cells), min(rows, r + max_radius_cells + 1)):
            for cc in range(max(0, c - max_radius_cells), min(cols, c + max_radius_cells + 1)):
                if map_array[rr, cc] >= self.frontier_occ_threshold:
                    d = math.hypot(rr - r, cc - c)
                    if d < best:
                        best = d

        if best == max_radius_cells + 1:
            best = max_radius_cells

        return best * self.map_data.info.resolution

    # ---------------------------------------------------------------------
    # Frontier scoring / goal generation
    # ---------------------------------------------------------------------
    def choose_best_frontier_goal(self, map_array, frontiers):
        if not frontiers or self.robot_position is None:
            return None

        clusters = self.cluster_frontiers(frontiers)
        rx, ry = self.robot_position
        rows, cols = map_array.shape

        best_score = -1e9
        best_goal = None

        for cluster in clusters:
            if len(cluster) < self.min_cluster_size:
                continue

            # Choose a representative frontier point instead of the cluster centroid.
            # For large ring-like frontier bands, the centroid may fall near the robot.
            best_frontier_cell = None
            best_frontier_dist = -1.0
            for cell in cluster:
                cx, cy = self.grid_to_world(cell[0], cell[1])
                d = math.hypot(cx - rx, cy - ry)
                if d > best_frontier_dist:
                    best_frontier_dist = d
                    best_frontier_cell = cell

            if best_frontier_cell is None:
                continue

            fr, fc = best_frontier_cell
            fx, fy = self.grid_to_world(fr, fc)

            # Vector from frontier point toward robot => move the goal back
            # into known free space instead of landing on the frontier itself.
            vx = rx - fx
            vy = ry - fy
            norm = math.hypot(vx, vy)
            if norm < 1e-6:
                continue
            vx /= norm
            vy /= norm

            selected_candidate = None
            selected_clearance = 0.0

            for offset_m in self.goal_offset_candidates_m:
                gx = fx + vx * offset_m
                gy = fy + vy * offset_m

                if self.is_blacklisted(gx, gy):
                    continue

                gr, gc = self.world_to_grid(gx, gy)
                if not self.in_bounds(gr, gc, rows, cols):
                    continue
                if map_array[gr, gc] != 0:
                    continue
                if not self.local_clearance_ok(map_array, gr, gc):
                    continue

                clearance = self.estimate_clearance(map_array, gr, gc)
                selected_candidate = (gx, gy)
                selected_clearance = clearance
                break

            if selected_candidate is None:
                continue

            dist = math.hypot(selected_candidate[0] - rx, selected_candidate[1] - ry)
            if dist < self.min_goal_distance_m:
                continue

            # Prefer large clusters (often large open spaces), but also keep
            # goals reasonably close and with good clearance.
            score = (2.5 * len(cluster)) - (1.0 * dist) + (2.0 * selected_clearance)

            if score > best_score:
                best_score = score
                best_goal = {
                    "goal": selected_candidate,
                    "cluster_center": (fx, fy),
                    "cluster_size": len(cluster),
                    "score": score,
                    "clearance": selected_clearance,
                    "goal_distance": dist,
                }

        return best_goal

    # ---------------------------------------------------------------------
    # Nav2 goal handling
    # ---------------------------------------------------------------------
    def navigate_to(self, x, y):
        if self.in_prog:
            self.get_logger().info("Already navigating; not sending a new goal")
            return

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = "map"
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.orientation.w = 1.0

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_msg

        self.get_logger().info(f"Navigating to goal: x={x:.2f}, y={y:.2f}")
        self.nav_to_pose_client.wait_for_server()
        send_goal_future = self.nav_to_pose_client.send_goal_async(nav_goal)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Failed to send goal: {exc}")
            self.in_prog = False
            return

        if not goal_handle.accepted:
            self.get_logger().warning("Goal rejected")
            if self.goal is not None:
                self.add_failed_goal(*self.goal)
            self.in_prog = False
            self.current_goal_handle = None
            return

        self.get_logger().info("Goal accepted")
        self.current_goal_handle = goal_handle
        self.in_prog = True
        self.no_progress_ticks = 0
        self.last_progress_pose = self.robot_position

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.navigation_complete_callback)

    def cancel_current_goal(self, reason="Canceling current goal"):
        if self.current_goal_handle is None:
            self.in_prog = False
            return

        self.get_logger().warning(reason)
        try:
            cancel_future = self.current_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done_callback)
        except Exception as exc:
            self.get_logger().error(f"Failed to cancel goal: {exc}")
            self.in_prog = False
            self.current_goal_handle = None

    def cancel_done_callback(self, future):
        try:
            _ = future.result()
            self.get_logger().info("Cancel request sent to Nav2")
        except Exception as exc:
            self.get_logger().error(f"Cancel request failed: {exc}")
        finally:
            self.in_prog = False
            self.current_goal_handle = None
            self.no_progress_ticks = 0
            self.last_progress_pose = None

    def navigation_complete_callback(self, future):
        try:
            wrapped = future.result()
            status = wrapped.status
            result = wrapped.result

            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(
                    f"Navigation succeeded: error_code={result.error_code}, msg='{result.error_msg}'"
                )
                # Blacklist successful goal / frontier region temporarily so we do not
                # keep selecting the exact same near-robot region again and again.
                if self.goal is not None:
                    self.add_failed_goal(*self.goal)
                if self.goal_cluster_center is not None:
                    self.add_failed_goal(*self.goal_cluster_center)
            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warning(
                    f"Navigation canceled: error_code={result.error_code}, msg='{result.error_msg}'"
                )
            else:
                self.get_logger().error(
                    f"Navigation failed: status={status}, error_code={result.error_code}, msg='{result.error_msg}'"
                )
                if self.goal is not None:
                    self.add_failed_goal(*self.goal)
        except Exception as exc:
            self.get_logger().error(f"Navigation callback failed: {exc}")
            if self.goal is not None:
                self.add_failed_goal(*self.goal)
        finally:
            self.in_prog = False
            self.current_goal_handle = None
            self.no_progress_ticks = 0
            self.last_progress_pose = None

    # ---------------------------------------------------------------------
    # Progress monitoring and main exploration loop
    # ---------------------------------------------------------------------
    def monitor_progress(self):
        if self.robot_position is None or self.goal is None:
            return

        goal_error = self.euclidean(self.robot_position, self.goal)
        if goal_error <= self.goal_reached_margin_m:
            self.no_progress_ticks = 0
            self.last_progress_pose = self.robot_position
            return

        if self.last_progress_pose is None:
            self.last_progress_pose = self.robot_position
            self.no_progress_ticks = 0
            return

        moved = self.euclidean(self.robot_position, self.last_progress_pose)
        if moved < self.progress_epsilon_m:
            self.no_progress_ticks += 1
            self.get_logger().warning(
                f"Low progress detected ({self.no_progress_ticks}/{self.no_progress_limit}), moved {moved:.2f} m"
            )
            if self.no_progress_ticks >= self.no_progress_limit:
                if self.goal is not None:
                    self.add_failed_goal(*self.goal)
                if self.goal_cluster_center is not None:
                    self.add_failed_goal(*self.goal_cluster_center)
                self.cancel_current_goal(
                    "No progress detected; blacklisting current area and replanning"
                )
        else:
            self.no_progress_ticks = 0
            self.last_progress_pose = self.robot_position

    def explore(self):
        if self.map_data is None:
            self.get_logger().warning("No map data available")
            return
        if self.robot_position is None:
            self.get_logger().warning("No robot pose available yet")
            return

        self.prune_failed_goals()

        if self.in_prog:
            self.monitor_progress()
            return

        map_array = np.array(self.map_data.data, dtype=np.int16).reshape(
            (self.map_data.info.height, self.map_data.info.width)
        )

        frontiers = self.find_frontiers(map_array)
        if not frontiers:
            self.get_logger().info("No frontiers found. Exploration complete!")
            return

        self.get_logger().info(f"Detected {len(frontiers)} frontier cells")
        choice = self.choose_best_frontier_goal(map_array, frontiers)

        if choice is None:
            self.get_logger().warning("No safe frontier goal found")
            return

        goal_x, goal_y = choice["goal"]
        self.goal = (goal_x, goal_y)
        self.goal_cluster_center = choice["cluster_center"]

        robot_x, robot_y = self.robot_position
        self.get_logger().info(
            "Selected frontier goal: "
            f"goal=({goal_x:.2f}, {goal_y:.2f}), "
            f"cluster_size={choice['cluster_size']}, "
            f"clearance={choice['clearance']:.2f} m, "
            f"goal_distance={choice['goal_distance']:.2f} m, "
            f"robot=({robot_x:.2f}, {robot_y:.2f}), "
            f"score={choice['score']:.2f}"
        )
        self.navigate_to(goal_x, goal_y)


def main(args=None):
    rclpy.init(args=args)
    explorer_node = ExplorerNode()
    try:
        explorer_node.get_logger().info("Starting exploration...")
        rclpy.spin(explorer_node)
    except KeyboardInterrupt:
        explorer_node.get_logger().info("Exploration stopped by user")
    finally:
        explorer_node.destroy_node()
        rclpy.shutdown()
