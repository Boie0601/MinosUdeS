import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import numpy as np

ROW_SPACING  = 1.0  # metres between sweep rows
MIN_ROW_FREE = 5    # min free cells a row must have before we add waypoints for it


class ZigzagExplorerNode(Node):
    def __init__(self):
        super().__init__('zigzag_explorer')
        self.get_logger().info("Zigzag Explorer Node Started")

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)

        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.map_data       = None
        self.robot_x        = 0.0
        self.robot_y        = 0.0
        self.navigating     = False
        self.waypoints      = []    # list of (x, y) world coords still to visit
        self.visited_rows   = set() # grid row indices already swept

        self.timer = self.create_timer(3.0, self.explore)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def map_callback(self, msg):
        self.map_data = msg

    def pose_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    # ------------------------------------------------------------------
    # Waypoint generation
    # ------------------------------------------------------------------

    def generate_waypoints(self):
        """
        Boustrophedon sweep over the map.

        Key behaviours:
        - A row qualifies only if it has >= MIN_ROW_FREE known-free cells.
        - Already-visited rows are skipped so the robot doesn't backtrack
          to previously swept areas on regeneration.
        - The resulting row list is sorted by distance from the current
          robot position so the robot continues outward rather than
          jumping back to the origin.
        """
        info = self.map_data.info
        res  = info.resolution
        ox   = info.origin.position.x
        oy   = info.origin.position.y

        map_array = np.array(self.map_data.data).reshape(
            (info.height, info.width))

        free_mask = (map_array == 0)

        row_step = max(1, int(ROW_SPACING / res))

        row_data = []
        for r in range(0, info.height, row_step):
            if r in self.visited_rows:
                continue
            free_cols = np.where(free_mask[r, :])[0]
            if len(free_cols) < MIN_ROW_FREE:
                continue
            col_min = int(free_cols[0])
            col_max = int(free_cols[-1])
            world_y = r * res + oy
            row_data.append((r, world_y, col_min, col_max))

        if not row_data:
            return []

        # Keep rows in spatial order so the sweep is geometrically consecutive.
        # Find the row closest to the robot and rotate the list to start there,
        # then continue in ascending row-index order.
        robot_row = int((self.robot_y - oy) / res)
        start_idx = min(
            range(len(row_data)),
            key=lambda i: abs(row_data[i][0] - robot_row))
        row_data = row_data[start_idx:] + row_data[:start_idx]

        waypoints = []
        go_right  = True

        for r, world_y, col_min, col_max in row_data:
            if go_right:
                waypoints.append((col_min * res + ox, world_y))
                waypoints.append((col_max * res + ox, world_y))
            else:
                waypoints.append((col_max * res + ox, world_y))
                waypoints.append((col_min * res + ox, world_y))
            self.visited_rows.add(r)
            go_right = not go_right

        self.get_logger().info(
            f"Generated {len(waypoints)} zigzag waypoints across {len(row_data)} rows")
        return waypoints

    # ------------------------------------------------------------------
    # Navigation helpers
    # ------------------------------------------------------------------

    def navigate_to(self, x, y):
        goal_msg = PoseStamped()
        goal_msg.header.frame_id    = 'map'
        goal_msg.header.stamp       = self.get_clock().now().to_msg()
        goal_msg.pose.position.x    = x
        goal_msg.pose.position.y    = y
        goal_msg.pose.orientation.w = 1.0

        nav_goal      = NavigateToPose.Goal()
        nav_goal.pose = goal_msg

        self.get_logger().info(f"Zigzag: navigating to ({x:.2f}, {y:.2f})")
        self.nav_to_pose_client.wait_for_server()
        self.navigating = True
        future = self.nav_to_pose_client.send_goal_async(nav_goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning("Goal rejected, skipping waypoint")
            self.navigating = False
            if self.waypoints:
                self.waypoints.pop(0)
            return
        goal_handle.get_result_async().add_done_callback(self.navigation_complete_callback)

    def navigation_complete_callback(self, future):
        try:
            result = future.result().result
            self.get_logger().info(f"Waypoint reached: {result}")
        except Exception as e:
            self.get_logger().error(f"Navigation failed: {e}")
        finally:
            self.navigating = False
            if self.waypoints:
                self.waypoints.pop(0)

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def explore(self):
        if self.map_data is None:
            self.get_logger().warning("No map data available")
            return

        if self.navigating:
            return

        # Refill waypoints when the queue is empty
        if not self.waypoints:
            self.get_logger().info("Waypoints exhausted, regenerating from updated map")
            self.waypoints = self.generate_waypoints()

        if not self.waypoints:
            self.get_logger().info(
                "No new rows to sweep — exploration complete or map not grown yet")
            return

        x, y = self.waypoints[0]
        self.navigate_to(x, y)


def main(args=None):
    rclpy.init(args=args)
    node = ZigzagExplorerNode()
    try:
        node.get_logger().info("Starting zigzag exploration...")
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Zigzag exploration stopped by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()
