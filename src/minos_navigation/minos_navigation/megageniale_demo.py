import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class AllerRetourNode(Node):
    def __init__(self):
        super().__init__('aller_retour')
        # Points dans le frame 'map' : [x, y, yaw]
        self.declare_parameter('point_a', [0.0, 0.0, 0.0])
        self.declare_parameter('point_b', [-3.419, -0.689, -2.005])

        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # Pour vrai robot
        # self.create_subscription(String, 'robot_state', self.state_cb, 10)
        # Pour simuler
        self.create_subscription(String, '/minos/state_request', self.state_cb, 10)

        self.active = False
        self.goal_handle = None
        self.target_idx = 1  # commence vers B

    # --- Réaction à la machine à états ---
    def state_cb(self, msg):
        if msg.data == 'Autonome' and not self.active:
            self.active = True
            self.send_next_goal()
        elif msg.data != 'Autonome' and self.active:
            self.active = False
            self.cancel_goal()

    # --- Gestion des buts Nav2 ---
    def make_pose(self, p):
        import math
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = p[0], p[1]
        pose.pose.orientation.z = math.sin(p[2] / 2)
        pose.pose.orientation.w = math.cos(p[2] / 2)
        return pose

    def send_next_goal(self):
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error("Nav2 indisponible")
            return
        if self.target_idx == 0:
            name = 'point_a'
        else:
            name = 'point_b'
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(self.get_parameter(name).value)
        self.get_logger().info(f"Envoi du but vers {name}")
        self.client.send_goal_async(goal).add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error("But refusé par Nav2")
            return
        self.goal_handle = gh
        if not self.active:          # l'état a changé pendant l'envoi
            self.cancel_goal()
            return
        gh.get_result_async().add_done_callback(self.result_cb)

    def result_cb(self, future):
        status = future.result().status
        self.goal_handle = None
        if not self.active:
            return
        # TODO: and le bras robot dit que c'est ok de bouger
        # if status == GoalStatus.STATUS_SUCCEEDED and self.bras_ur_done == True:
        #   Vas a autre goal
        #   Est revenue vers le robot, attent que le robot aille fini
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.target_idx = 1 - self.target_idx   # alterne A <-> B
            self.send_next_goal()
        else:
            self.get_logger().warn(f"But terminé avec statut {status}")
            # À toi de choisir : réessayer, ou demander Start via /minos/state_request

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.get_logger().info("Annulation du but Nav2")
            self.goal_handle.cancel_goal_async()


def main():
    rclpy.init()
    rclpy.spin(AllerRetourNode())


if __name__ == '__main__':
    main()
