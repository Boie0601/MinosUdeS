#!/usr/bin/env python3
import select
import sys
import termios
import tty
from typing import Optional

import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import (  # pyright: ignore[reportMissingImports]
    Twist,
)
from rclpy.node import Node  # pyright: ignore[reportMissingImports]
from std_msgs.msg import String, Bool  # Ajout de Bool
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy# Pour le Transient Local

LINEAR_SPEED = 0.25  # m/s
# À CONFIRMER ON VEUT QUOI
ANGULAR_SPEED = 0.7  # rad/s


class KeyController(Node):
    node_instance: Optional["KeyController"] = None

    def __init__(self):
        super().__init__("keyboard_controller")
        KeyController.node_instance = self

        # Publish TwistStamped as the tutorial's bridge expects
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 1)

        # Publish TwistStamped as the tutorial's bridge expects
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.publisher_state = self.create_publisher(String, '/key_state', qos)

        # QoS pour que le message soit conservé (Transient Local)
        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        # 1. Publisher pour notifier la State Machine
        self.status_pub = self.create_publisher(Bool, '/manuel_active', latch_qos)

        # On envoie immédiatement "True" au démarrage
        status_msg = Bool()
        status_msg.data = True
        self.status_pub.publish(status_msg)

        # Nouvel abonnement pour l'urgence venant du PLC
        self.subscription_robot_state = self.create_subscription(
            String,
            'robot_state',
            self.robot_state_callback,
            10)

        self.robot_state = ""

        self.command_message = Twist()
        self.create_timer(0.1, self.publish_command)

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
        self.get_logger().info(
            "Pour changer l'état de la machine à état utilisez:"
        )
        self.get_logger().info(
            "P: Manuel, O: Automatique, I: Follower, U: Urgence, Y: Fin urgence"
        )


    def clip_speed(self, cmd: Twist) -> Twist:
        cmd.linear.x = min(max(cmd.linear.x, -LINEAR_SPEED), LINEAR_SPEED)
        cmd.angular.z = min(max(cmd.angular.z, -ANGULAR_SPEED), ANGULAR_SPEED)
        return cmd

    def robot_state_callback(self, msg):
        self.robot_state = msg.data
        #print(f"{self.robot_state}")

    def publish_command(self):

        last_key_pressed = ""
        if select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
                last_key_pressed = key
                if key == "\x03":  # Ctrl+C
                    rclpy.shutdown()
                    return

        if last_key_pressed in ["p", "o", "i", "u", "y"]:
                mapping = {
                    "p": "Manuel",
                    "o": "Autonome",
                    "i": "Follower",
                    "u": "Urgence",
                    "y": "Fin"
                }
                # self.get_logger().info(f"Touche : {last_key_pressed}")
                msg = String()
                msg.data = mapping[last_key_pressed]
                self.publisher_state.publish(msg)
                return

        if self.robot_state == "Arret_Urgence":
            # 1. On vide la commande stockée pour repartir de zéro
            self.command_message.linear.x = 0.0
            self.command_message.angular.z = 0.0

            # 2. On vide le tampon du clavier pour ignorer les touches
            # pressées pendant l'urgence
            while select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.read(1)
            print(f"États d'urgnece activé, les commandes de vitesse ne sont pas envoyées.")
            return

        else:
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
            # else:
            #     return

            self.cmd = self.clip_speed(cmd)

            # Wrap into TwistStamped and publish
            #ts = Twist()
            #ts.header.stamp = self.get_clock().now().to_msg()
            #ts.header.frame_id = "base_link"  # set to your control frame if different
            #ts.twist = cmd
            self.publisher.publish(self.cmd)
            self.get_logger().info(f"Touche : {last_key_pressed}")

    def destroy_node(self):
        try:
            msg = Bool()
            msg.data = False
            self.status_pub.publish(msg)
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
