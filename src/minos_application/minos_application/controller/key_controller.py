#!/usr/bin/env python3
import select
import sys
import termios
import tty
from typing import Optional
from std_msgs.msg import String

import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Twist,
)
from rclpy.node import Node  # pyright: ignore[reportMissingImports]

LINEAR_SPEED = 1.0  # m/s
# À CONFIRMER ON VEUT QUOI
ANGULAR_SPEED = 0.5  # rad/s


class KeyController(Node):
    node_instance: Optional["KeyController"] = None

    def __init__(self):
        super().__init__("keyboard_controller")
        KeyController.node_instance = self

        # Publish TwistStamped as the tutorial's bridge expects
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 1)

        self.command_message = Twist()
        self.create_timer(0.1, self.publish_command)

        # Nouvel abonnement pour l'urgence venant du PLC
        self.subscription_robot_state = self.create_subscription(
            String,
            'robot_state',
            self.robot_state_callback,
            10)
        
        self.robot_state = ""

        # Prepare terminal in raw mode (no Enter needed)
        try:
            self.settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        except Exception as e:
            self.get_logger().warn(
                f"Terminal raw mode not available: {e}. "
                "Run this node in a regular terminal, not inside a backgrounded launch."
            )

        self.get_logger().info("Keyboard Controller started.")
        self.get_logger().info("Use WASD to move. Space to stop. Ctrl+C to quit.")
        self.get_logger().info(
            "W: Forward, S: Backward, A: Turn Left, D: Turn Right, SPACE: Stop"
        )
    
    def robot_state_callback(self, msg):
        self.robot_state = msg.data    
        #print(f"{self.robot_state}")

    def clip_speed(self, cmd: Twist) -> Twist:
        cmd.linear.x = min(max(cmd.linear.x, -LINEAR_SPEED), LINEAR_SPEED)
        cmd.angular.z = min(max(cmd.angular.z, -ANGULAR_SPEED), ANGULAR_SPEED)
        return cmd

    def publish_command(self):
        if self.robot_state == "Arret_Urgence":
            # 1. On vide la commande stockée pour repartir de zéro
            self.command_message.linear.x = 0.0
            self.command_message.angular.z = 0.0
            
            # 2. On vide le tampon du clavier pour ignorer les touches 
            # pressées pendant l'urgence
            while select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.read(1)
            print(f"Can't publish speed commands, emergency stop active mod done")
            return
        else:
            last_key_pressed = ""
            if select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
                last_key_pressed = key
                if key == "\x03":  # Ctrl+C
                    rclpy.shutdown()
                    return

            cmd = self.command_message
            if last_key_pressed == "w":
                cmd.linear.x += LINEAR_SPEED
            elif last_key_pressed == "s":
                cmd.linear.x -= LINEAR_SPEED
            elif last_key_pressed == "a":
                cmd.angular.z += ANGULAR_SPEED
            elif last_key_pressed == "d":
                cmd.angular.z -= ANGULAR_SPEED
            elif last_key_pressed == " ":
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

                cmd = self.clip_speed(cmd)

<<<<<<< HEAD
                # Wrap into TwistStamped and publish
                ts = TwistStamped()
                ts.header.stamp = self.get_clock().now().to_msg()
                ts.header.frame_id = "base_link"  # set to your control frame if different
                ts.twist = cmd
                self.publisher.publish(ts)
                self.get_logger().info(f"Touche : {last_key_pressed}")
=======
            # Wrap into TwistStamped and publish
            ts = Twist()
            # ts.header.stamp = self.get_clock().now().to_msg()
            # ts.header.frame_id = "base_link"  # set to your control frame if different
            ts = cmd
            self.publisher.publish(ts)
            self.get_logger().info(f"Touche : {last_key_pressed}")
>>>>>>> 5307e76 (Added the real robot to the simulation. Control seems fine need to adjust the base of all sensors.)

    def destroy_node(self):
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    controller = KeyController()
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
