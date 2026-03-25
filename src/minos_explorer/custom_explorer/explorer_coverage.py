import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import numpy as np

GRID_SPACING     = 0.8   # metres between grid waypoints
MAX_FAILURES     = 2     # blacklist a waypoint after this many failures
MIN_GOAL_DIST    = 0.3   # metres — don't send a goal if robot is already this close


class CoverageExplorerNode(Node):
    def __init__(self):
        super().__init__('coverage_explorer')
        self.get_logger().info("Coverage Explorer Node Started")

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.map_data         = None
        self.robot_x          = 0.0
        self.robot_y          = 0.0
        self.navigating       = False
        self.current_goal     = None          # (x, y) being navigated to now

        # Waypoint pool: keyed by (grid_ix, grid_iy) → (world_x, world_y)
        self.pending   = {}   # not yet visited
        self.visited   = set()  # successfully completed keys
        self.failures  = {}   # (gx, gy) → fail count
        self.blacklist = set()

        self.timer = self.create_timer(2.0, self.explore)

    # ------------------------------------------------------------------
    # Subscribers
    # ------------------------------------------------------------------

    def map_callback(self, msg):
        self.map_data = msg

    def pose_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    # ------------------------------------------------------------------
    # Grid management
    # ------------------------------------------------------------------

    def _world_to_grid(self, wx, wy):
        return (round(wx / GRID_SPACING), round(wy / GRID_SPACING))

    def merge_new_waypoints(self):
        """Scan current map and add grid points that land on free cells."""
        info      = self.map_data.info
        res       = info.resolution
        ox        = info.origin.position.x
        oy        = info.origin.position.y
        map_array = np.array(self.map_data.data).reshape(
            (info.height, info.width))

        step = max(1, int(GRID_SPACING / res))
        added = 0

        for r in range(0, info.height, step):
            for c in range(0, info.width, step):
                if map_array[r, c] != 0:   # only confirmed free cells
                    continue
                wx = c * res + ox
                wy = r * res + oy
                key = self._world_to_grid(wx, wy)
                if key in self.pending or key in self.visited or key in self.blacklist:
                    continue
                self.pending[key] = (wx, wy)
                added += 1

        if added:
            self.get_logger().info(
                f"Added {added} waypoints ({len(self.pending)} pending)")

    def nearest_waypoint(self):
        """Return the key of the pending waypoint closest to the robot."""
        if not self.pending:
            return None
        keys = list(self.pending.keys())
        pts  = np.array([self.pending[k] for k in keys])
        d    = np.sqrt((pts[:, 0] - self.robot_x) ** 2 +
                       (pts[:, 1] - self.robot_y) ** 2)
        return keys[int(np.argmin(d))]

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------

    def navigate_to(self, key, x, y):
        # Set navigating immediately so timer callbacks during wait_for_server
        # don't re-enter and send the same goal multiple times.
        self.navigating   = True
        self.current_goal = key
        self.pending.pop(key, None)  # Remove now; re-add in _on_failure if needed

        goal_msg = PoseStamped()
        goal_msg.header.frame_id    = 'map'
        goal_msg.header.stamp       = self.get_clock().now().to_msg()
        goal_msg.pose.position.x    = x
        goal_msg.pose.position.y    = y
        goal_msg.pose.orientation.w = 1.0

        nav_goal      = NavigateToPose.Goal()
        nav_goal.pose = goal_msg

        self.get_logger().info(f"Coverage: going to ({x:.2f}, {y:.2f})")
        self.nav_client.wait_for_server()
        future = self.nav_client.send_goal_async(nav_goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning("Goal rejected")
            self._on_failure(self.current_goal)
            return
        goal_handle.get_result_async().add_done_callback(
            self.navigation_complete_callback)

    def navigation_complete_callback(self, future):
        try:
            future.result()
            self.visited.add(self.current_goal)
            self.failures.pop(self.current_goal, None)
            self.get_logger().info("Waypoint reached")
        except Exception as e:
            self.get_logger().error(f"Navigation failed: {e}")
            self._on_failure(self.current_goal)
        finally:
            self.navigating   = False
            self.current_goal = None

    def _on_failure(self, key):
        count = self.failures.get(key, 0) + 1
        self.failures[key] = count
        if count >= MAX_FAILURES:
            self.get_logger().warning(f"Blacklisting waypoint {key}")
            self.blacklist.add(key)
            self.failures.pop(key, None)
        else:
            # Put it back so it can be retried
            wx, wy = (key[0] * GRID_SPACING, key[1] * GRID_SPACING)
            self.pending[key] = (wx, wy)
        self.navigating   = False
        self.current_goal = None

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def explore(self):
        if self.map_data is None:
            self.get_logger().warning("No map data yet")
            return

        if self.navigating:
            return

        self.merge_new_waypoints()

        if not self.pending:
            self.get_logger().info("All waypoints visited — coverage complete")
            return

        key = self.nearest_waypoint()
        x, y = self.pending[key]

        # Skip if already close enough
        dist = np.sqrt((x - self.robot_x) ** 2 + (y - self.robot_y) ** 2)
        if dist < MIN_GOAL_DIST:
            self.pending.pop(key, None)
            return

        self.navigate_to(key, x, y)


def main(args=None):
    rclpy.init(args=args)
    node = CoverageExplorerNode()
    try:
        node.get_logger().info("Starting coverage exploration...")
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Coverage exploration stopped by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()
