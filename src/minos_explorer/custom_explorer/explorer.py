import math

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
    # q is geometry_msgs.msg.Quaternion
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class ExplorerNode(Node):
    def __init__(self):
        super().__init__("explorer")
        self.get_logger().info("Explorer Node Started")

        # Subscriber to the map topic
        self.map_sub = self.create_subscription(
            OccupancyGrid, "/map", self.map_callback, 10
        )

        # Action client for navigation
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # Visited frontiers set
        self.visited_frontiers = set()

        # Map and position data
        self.map_data = None
        self.robot_position = (0, 0)  # Placeholder, update from localization
        self.goal = (0, 0)
        self.pre_error = 0
        self.origin_frontier = (0, 0)  # Placeholder, update from localization

        self.in_prog = False
        self.still_here = 0

        # Timer for periodic exploration
        self.timer = self.create_timer(5.0, self.explore)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # update at 10 Hz
        self.pose_timer = self.create_timer(0.1, self.get_pose)

    def get_pose(self):
        try:
            # Use base_footprint if your robot uses that instead of base_link
            t = self.tf_buffer.lookup_transform("map", "base_link", Time())

            x = t.transform.translation.x
            y = t.transform.translation.y
            yaw = yaw_from_quat(t.transform.rotation)
            self.robot_position = (x, y)
            # self.get_logger().info(f"map pose: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad")
            # return robot_position
        except TransformException as ex:
            self.get_logger().debug(f"TF not ready: {ex}")
            # return (0, 0)

    def map_callback(self, msg):
        self.map_data = msg
        self.get_logger().info("Map received")

    def navigate_to(self, x, y):
        if self.in_prog:
            self.get_logger().info("Already navigating; not sending a new goal.")
            return

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = "map"
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.orientation.w = 1.0

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_msg

        self.get_logger().info(f"Navigating to goal: x={x}, y={y}")

        self.nav_to_pose_client.wait_for_server()

        send_goal_future = self.nav_to_pose_client.send_goal_async(nav_goal)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warning("Goal rejected!")
            self.in_prog = False
            return

        self.get_logger().info("Goal accepted")
        self.in_prog = True

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.navigation_complete_callback)

    def navigation_complete_callback(self, future):
        try:
            wrapped = future.result()
            status = wrapped.status
            result = wrapped.result  # NavigateToPose.Result()

            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(
                    f"Navigation SUCCEEDED: error_code={result.error_code}, msg='{result.error_msg}'"
                )
                self.in_prog = False

            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warn("Navigation CANCELED (likely preempted)")
                if result.error_code == 0:
                    self.in_prog = True
                else:
                    self.in_prog = False
            else:
                self.get_logger().error(
                    f"Navigation FAILED: status={status}, error_code={result.error_code}, msg='{result.error_msg}'"
                )

        except Exception as e:
            self.get_logger().error(f"Navigation failed: {e}")
        # finally:
        #     self.in_prog = False

    def find_frontiers(self, map_array, occ_threshold=0):
        """
        Detect frontiers in the occupancy grid map.
        """
        frontiers = []
        rows, cols = map_array.shape

        # Iterate through each cell in the map
        for r in range(1, rows - 1):
            for c in range(1, cols - 1):
                if map_array[r, c] == 0:  # Free cell
                    # Check if any neighbors are unknown
                    neighbors = map_array[r - 1 : r + 2, c - 1 : c + 2].flatten()

                    has_unknown = (neighbors == -1).any()
                    has_occupied = (neighbors >= occ_threshold).any()

                    if has_unknown and not has_occupied:
                        frontiers.append((r, c))

        # self.get_logger().info(f"Found {len(frontiers)} frontiers")
        return frontiers

    def choose_frontier(self, frontiers, min_distance=0.0):
        """
        Choose the closest frontier to the origin_frontier.
        """
        robot_row, robot_col = self.robot_position
        # min_distance = 0.5
        chosen_frontier = None

        for frontier in frontiers:
            if frontier in self.visited_frontiers:
                continue
            front_x = (
                frontier[1] * self.map_data.info.resolution
                + self.map_data.info.origin.position.x
            )
            front_y = (
                frontier[0] * self.map_data.info.resolution
                + self.map_data.info.origin.position.y
            )
            distance = np.sqrt((robot_row - front_x) ** 2 + (robot_col - front_y) ** 2)
            if distance > min_distance:
                # min_distance = distance
                chosen_frontier = frontier
                break

        if chosen_frontier:
            self.visited_frontiers.add(chosen_frontier)
            self.get_logger().info(f"Chosen frontier: {chosen_frontier}")
        else:
            self.get_logger().warning("No valid frontier found")

        return chosen_frontier

    def drop_closest_frontiers(self, frontiers):
        # self.get_logger().info(f"Frontiers NOT FILTERED: {len(frontiers)}")

        filtered_frontiers = []
        for i in range(len(frontiers) - 1):
            current_front = np.linalg.norm(np.array(frontiers[i]))
            next_current_front = np.linalg.norm(np.array(frontiers[i + 1]))

            if abs(current_front - next_current_front) > 0.2:
                filtered_frontiers.append(frontiers[i])

        # self.get_logger().info(f"Frontiers FILTERED {len(filtered_frontiers)}")
        return filtered_frontiers

    def explore(self):
        if self.map_data is None:
            self.get_logger().warning("No map data available")
            return
        if self.in_prog:
            # self.get_logger().info("Goal in progress; skipping explore tick.")
            robot_position = self.robot_position

            error = np.linalg.norm(np.array(self.goal) - np.array(robot_position))

            if abs(error - self.pre_error) < 0.01:
                # self.still_here = self.still_here + 1
                self.in_prog = False
            self.get_logger().info(f"D_error: {abs(error - self.pre_error)}")

            self.pre_error = error
            return
        # else:
        #     self.still_here = 0

        # Checker pour ne pas verifier toute la map en entiereter.
        # Donner genre 500X500 (sous-section de la map), Si on voit pas de frontiere aller directemont au
        # point le plus loin (dequoi du genre)
        map_array = np.array(self.map_data.data).reshape(
            (self.map_data.info.height, self.map_data.info.width)
        )

        frontiers = self.find_frontiers(map_array, occ_threshold=50)
        if not frontiers:
            self.get_logger().info("No frontiers found. Exploration complete!")
            return
        self.get_logger().info(f"Frontiers NOT FILTERED: {len(frontiers)}")

        if len(frontiers) > 10:
            frontiers = self.drop_closest_frontiers(frontiers)

        self.get_logger().info(f"Frontiers FILTERED {len(frontiers)}")

        min_distance = 0.0
        if len(frontiers) > 100:
            min_distance = 1.0
        elif len(frontiers) > 50:
            min_distance = 0.5
        elif len(frontiers) > 20:
            min_distance = 0.3
        elif len(frontiers) > 10:
            min_distance = 0.2

        chosen_frontier = self.choose_frontier(frontiers, min_distance=min_distance)
        if not chosen_frontier:
            return

        goal_x = (
            chosen_frontier[1] * self.map_data.info.resolution
            + self.map_data.info.origin.position.x
        )
        goal_y = (
            chosen_frontier[0] * self.map_data.info.resolution
            + self.map_data.info.origin.position.y
        )
        self.goal = (goal_x, goal_y)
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
