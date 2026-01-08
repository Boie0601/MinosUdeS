import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import tty
import termios
import select 


class KeyController(Node):
    node_instance = None

    def __init__(self):
        super().__init__('keyboard_controller')
        KeyController.node_instance = self

        self.__publisher = self.create_publisher(Twist, 'cmd_vel', 1)

        self.linear_speed = 0.2  # meters/second
        self.angular_speed = 0.3 # radians/second

        self.command_message = Twist() 
        self.create_timer(0.1, self.publish_command)

        # Save terminal settings and set to raw mode (dont have to press enter)
        self.settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

        self.get_logger().info('Keyboard Controller Node started.')
        self.get_logger().info('Use WASD to move. Space to stop. Ctrl+C to quit.')
        self.get_logger().info('W: Forward, S: Backward, A: Turn Left, D: Turn Right, SPACE: Stop')

    def clip_speed(self, cmd:Twist) -> Twist:
        """
        Clips the linear and angular speeds to the defined limits.
        """
        cmd.linear.x = self.linear_speed if cmd.linear.x > self.linear_speed else cmd.linear.x
        cmd.linear.x = -self.linear_speed if cmd.linear.x < -self.linear_speed else cmd.linear.x
        cmd.angular.z = self.angular_speed if cmd.angular.z > self.angular_speed else cmd.angular.z
        cmd.angular.z = -self.angular_speed if cmd.angular.z < -self.angular_speed else cmd.angular.z
        return cmd

    def publish_command(self):
        """
        Reads the last key pressed and publishes the corresponding Twist message.
        """
        last_key_pressed = ''
        # Use select to check if a key is pressed
        if select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
            last_key_pressed = key
            if key == '\x03':  # Ctrl+C
                rclpy.shutdown()
                return

            command_message = self.command_message
            # self.get_logger().info(f'line: {command_message.linear.x}')

            if last_key_pressed == 'w':
                command_message.linear.x = command_message.linear.x + self.linear_speed
            elif last_key_pressed == 's':
                command_message.linear.x = command_message.linear.x - self.linear_speed
            elif last_key_pressed == 'a':
                command_message.angular.z = command_message.angular.z + self.angular_speed
            elif last_key_pressed == 'd':
                command_message.angular.z = command_message.angular.z - self.angular_speed
            elif last_key_pressed == ' ':
                command_message.linear.x = 0.0
                command_message.angular.z = 0.0
            else:
                command_message.linear.x = 0.0
                command_message.angular.z = 0.0

            command_message = self.clip_speed(command_message)
            self.__publisher.publish(command_message)
            self.get_logger().info(f'Touche : {last_key_pressed}')
            # self.get_logger().info(f'Publishing: linear_x={command_message.linear.x}, angular_z={command_message.angular.z}')

    def destroy_node(self):
        # Restore terminal settings to default
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    controller = KeyController()

    try:
        rclpy.spin(controller)
    except KeyboardInterrupt: # Handle Ctrl+C gracefully
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()