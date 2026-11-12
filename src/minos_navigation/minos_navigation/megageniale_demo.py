import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class AllerRetourNode(Node):
    def __init__(self):
        super().__init__('aller_retour')
        # Points dans le frame 'map' : [x, y, yaw]
        self.declare_parameter('point_a', [-3.538, 2.507, -0.756])
        self.declare_parameter('point_b', [-0.393, 0.514, 2.479])

        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # Pour vrai robot
        # self.create_subscription(String, 'robot_state', self.state_cb, 10)
        # Pour simuler
        self.create_subscription(String, '/minos/state_request', self.state_cb, 10)
        # Flag du bras UR : True = ok pour bouger vers le prochain but
        self.create_subscription(Bool, '/minos/bras_ur_done', self.bras_ur_cb, 10)

        self.active = False
        self.goal_handle = None
        self.target_idx = 1  # commence vers B
        self.bras_ur_done = False      # dernière valeur reçue du bras
        self.waiting_for_bras = False  # but atteint, en attente du bras

    # --- Réaction à la machine à états ---
    def state_cb(self, msg):
        if msg.data == 'Autonome' and not self.active:
            self.active = True
            self.send_next_goal()
        elif msg.data != 'Autonome' and self.active:
            self.active = False
            self.waiting_for_bras = False
            self.cancel_goal()

    # --- Flag du bras UR ---
    def bras_ur_cb(self, msg):
        self.bras_ur_done = msg.data
        if self.bras_ur_done and self.waiting_for_bras and self.active:
            self.get_logger().info("Bras UR terminé, on repart")
            self.go_to_next_goal()

    def go_to_next_goal(self):
        self.waiting_for_bras = False
        self.bras_ur_done = False   # consommer le flag pour le prochain arrêt
        self.target_idx = 1 - self.target_idx   # alterne A <-> B
        self.send_next_goal()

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
        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.bras_ur_done:
                self.go_to_next_goal()
            else:
                # Attend que le bras publie True sur /minos/bras_ur_done
                self.get_logger().info("But atteint, en attente du bras UR")
                self.waiting_for_bras = True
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
