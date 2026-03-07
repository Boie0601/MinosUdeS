import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class RemoteCommander(Node):
    def __init__(self):
        super().__init__('remote_commander')
        self.publisher_ = self.create_publisher(String, 'robot_command', 10)
        
        # On envoie "auto" après 2 secondes pour tester
        self.timer = self.create_timer(2.0, self.send_test_command)

    def send_test_command(self):
        msg = String()
        msg.data = "auto"
        self.publisher_.publish(msg)
        self.get_logger().info('Commande "auto" envoyée !')
        self.timer.cancel() # On ne l'envoie qu'une fois

def main():
    rclpy.init()
    node = RemoteCommander()
    rclpy.spin(node)
    rclpy.shutdown()
