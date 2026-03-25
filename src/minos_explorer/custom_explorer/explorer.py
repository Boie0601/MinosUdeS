import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import numpy as np

GOAL_TOLERANCE = 0.3        # metres — distance to consider two goals identical
MAX_SAME_GOAL_ATTEMPTS = 2  # blacklist goal after this many consecutive tries


class ExplorerNode(Node):
    def __init__(self):
        super().__init__('explorer')
        self.get_logger().info("Explorer Node Started")

        # Subscriber to the map topic
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)

        # Action client for navigation
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Visited frontiers set
        self.visited_frontiers = set()

        # Map and position data
        self.map_data = None
        self.robot_position = (0, 0)  # Placeholder, update from localization

        # Navigation state flag
        self.navigating = False

        # Repeated-goal tracking
        self.last_goal = None           # (x, y) world coords of last sent goal
        self.same_goal_attempts = 0
        self.blacklisted_goals = []     # goals that failed MAX_SAME_GOAL_ATTEMPTS times

        # Timer for periodic exploration
        self.timer = self.create_timer(5.0, self.explore)

    def map_callback(self, msg):
        self.map_data = msg
        self.get_logger().info("Map received")

    def navigate_to(self, x, y):
        """
        Send navigation goal to Nav2.
        """
        goal_msg = PoseStamped()
        goal_msg.header.frame_id = 'map'
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.orientation.w = 1.0  # Facing forward

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_msg

        self.get_logger().info(f"Navigating to goal: x={x}, y={y}")

        # Wait for the action server
        self.nav_to_pose_client.wait_for_server()

        # Send the goal and register a callback for the result
        self.navigating = True
        send_goal_future = self.nav_to_pose_client.send_goal_async(nav_goal)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """
        Handle the goal response and attach a callback to the result.
        """
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warning("Goal rejected!")
            self.navigating = False
            self.last_goal = None
            return

        self.get_logger().info("Goal accepted")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.navigation_complete_callback)

    def navigation_complete_callback(self, future):
        """
        Callback to handle the result of the navigation action.
        """
        try:
            result = future.result().result
            self.get_logger().info(f"Navigation completed with result: {result}")
        except Exception as e:
            self.get_logger().error(f"Navigation failed: {e}")
        finally:
            self.navigating = False

    def find_frontiers(self, map_array):
        """
        Detect frontiers in the occupancy grid map.
        """
        frontiers = []
        rows, cols = map_array.shape

        # Iterate through each cell in the map
        for r in range(1, rows - 1):
            for c in range(1, cols - 1):
                if map_array[r, c] == 0:  # Free cell
                    neighbors = map_array[r-1:r+2, c-1:c+2].flatten()
                    # Must border unknown space but not be adjacent to any obstacle
                    if -1 in neighbors and not np.any(neighbors > 0):
                        frontiers.append((r, c))

        self.get_logger().info(f"Found {len(frontiers)} frontiers")
        return frontiers

    def choose_frontier(self, frontiers):
        """
        Choose the closest frontier to the robot.
        """
        robot_row, robot_col = self.robot_position
        min_distance = float('inf')
        chosen_frontier = None
        

        for frontier in frontiers:
            if frontier in self.visited_frontiers:
                continue

            distance = np.sqrt((robot_row - frontier[0])**2 + (robot_col - frontier[1])**2)
            if distance < min_distance:
                min_distance = distance
                chosen_frontier = frontier

        if chosen_frontier:
            self.visited_frontiers.add(chosen_frontier)
            self.get_logger().info(f"Chosen frontier: {chosen_frontier}")
        else:
            self.get_logger().warning("No valid frontier found")

        return chosen_frontier

    def _is_blacklisted(self, x, y):
        for bx, by in self.blacklisted_goals:
            if np.sqrt((x - bx) ** 2 + (y - by) ** 2) < GOAL_TOLERANCE:
                return True
        return False

    def _same_as_last_goal(self, x, y):
        if self.last_goal is None:
            return False
        lx, ly = self.last_goal
        return np.sqrt((x - lx) ** 2 + (y - ly) ** 2) < GOAL_TOLERANCE

    def explore(self):
        if self.map_data is None:
            self.get_logger().warning("No map data available")
            return

        if self.navigating:
            self.get_logger().info("Navigation in progress, skipping exploration tick")
            return

        # Convert map to numpy array
        map_array = np.array(self.map_data.data).reshape(
            (self.map_data.info.height, self.map_data.info.width))

        # Detect frontiers
        frontiers = self.find_frontiers(map_array)

        if not frontiers:
            self.get_logger().info("No frontiers found. Exploration complete!")
            # self.shutdown_robot()
            return

        # Choose the closest non-blacklisted frontier
        chosen_frontier = self.choose_frontier(frontiers)

        if not chosen_frontier:
            self.get_logger().warning("No frontiers to explore")
            return

        # Convert the chosen frontier to world coordinates
        goal_x = chosen_frontier[1] * self.map_data.info.resolution + self.map_data.info.origin.position.x
        goal_y = chosen_frontier[0] * self.map_data.info.resolution + self.map_data.info.origin.position.y

        # Check if this is the same goal we've been stuck on
        if self._is_blacklisted(goal_x, goal_y):
            self.get_logger().warning(f"Goal ({goal_x:.2f}, {goal_y:.2f}) is blacklisted, skipping")
            return

        if self._same_as_last_goal(goal_x, goal_y):
            self.same_goal_attempts += 1
            self.get_logger().warning(
                f"Same goal attempt {self.same_goal_attempts}/{MAX_SAME_GOAL_ATTEMPTS}: ({goal_x:.2f}, {goal_y:.2f})")
            if self.same_goal_attempts >= MAX_SAME_GOAL_ATTEMPTS:
                self.get_logger().warning(f"Blacklisting goal ({goal_x:.2f}, {goal_y:.2f})")
                self.blacklisted_goals.append((goal_x, goal_y))
                self.same_goal_attempts = 0
                self.last_goal = None
                return
        else:
            self.same_goal_attempts = 0
            self.last_goal = (goal_x, goal_y)

        # Navigate to the chosen frontier
        self.navigate_to(goal_x, goal_y)

    # def shudown_robot(self):
    #     
    #
    #
    #     self.get_logger().info("Shutting down robot exploration")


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