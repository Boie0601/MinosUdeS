#!/usr/bin/env python3
import atexit
import select
import sys
import termios
import tty
from typing import Optional

import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import Twist  # pyright: ignore[reportMissingImports]
from rclpy.node import Node  # pyright: ignore[reportMissingImports]
from rclpy.qos import QoSProfile, DurabilityPolicy  # Pour le Transient Local
from std_msgs.msg import String, Bool

LINEAR_SPEED = 0.3  # m/s
# À CONFIRMER ON VEUT QUOI
ANGULAR_SPEED = 0.8  # rad/s


# ---------------------------------------------------------------------------
# Gestion du terminal : on sauvegarde l'état AVANT de toucher à quoi que ce
# soit et on garantit sa restauration, peu importe comment le programme se
# termine (Ctrl+C, exception, shutdown ROS, etc.).
# ---------------------------------------------------------------------------
_saved_term_settings = None


def _restore_terminal():
    global _saved_term_settings
    if _saved_term_settings is not None:
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, _saved_term_settings)
        except Exception:
            pass
        _saved_term_settings = None


def _setup_terminal(logger):
    global _saved_term_settings
    if not sys.stdin.isatty():
        logger.warn(
            "stdin n'est pas un terminal : mode clavier indisponible. "
            "Lancez ce noeud dans un terminal normal (pas dans un launch en arrière-plan)."
        )
        return
    try:
        _saved_term_settings = termios.tcgetattr(sys.stdin)
        atexit.register(_restore_terminal)  # filet de sécurité
        tty.setcbreak(sys.stdin.fileno())
    except Exception as e:
        logger.warn(f"Terminal raw mode not available: {e}.")
        _saved_term_settings = None


class KeyController(Node):
    node_instance: Optional["KeyController"] = None

    def __init__(self):
        super().__init__("keyboard_controller")
        KeyController.node_instance = self

        self.publisher = self.create_publisher(Twist, "/cmd_vel", 1)
        self.publisher_state = self.create_publisher(String, "/key_state", 1)
        

        # QoS pour que le message soit conservé (Transient Local)
        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        # Publisher pour notifier la State Machine
        self.status_pub = self.create_publisher(Bool, "/manuel_active", latch_qos)
        self.status_pub.publish(Bool(data=True))

        # Abonnement pour l'urgence venant du PLC
        self.subscription_robot_state = self.create_subscription(
            String, "robot_state", self.robot_state_callback, 10
        )
        self.robot_state = ""

        self.subscription_plc_state = self.create_subscription(
            String, "plc_state", self.plc_state_callback, 10
        )
        self.plc_state = ""

        self.command_message = Twist()
        self.create_timer(0.1, self.publish_command)

        _setup_terminal(self.get_logger())

        self.get_logger().info("Keyboard Controller started.")
        self.get_logger().info("Use WASD to move. Space to stop. Ctrl+C to quit.")
        self.get_logger().info(
            "W: Forward, S: Backward, A: Turn Left, D: Turn Right, "
            "X: Stop turning, SPACE: Stop"
        )
        self.get_logger().info("Pour changer l'état de la machine à état utilisez:")
        self.get_logger().info(
            "P: Manuel, O: Automatique, I: Follower, U: Urgence, Y: Fin urgence"
        )

    def clip_speed(self, cmd: Twist) -> Twist:
        cmd.linear.x = min(max(cmd.linear.x, -LINEAR_SPEED), LINEAR_SPEED)
        cmd.angular.z = min(max(cmd.angular.z, -ANGULAR_SPEED), ANGULAR_SPEED)
        return cmd

    def robot_state_callback(self, msg):
        previous = self.robot_state
        self.robot_state = msg.data

        # Entrée en Stop : remet la consigne à zéro (front montant seulement)
        if self.robot_state == "Stop" and previous != "Stop":
            self.command_message = Twist()
            self.publisher.publish(Twist())
            self.get_logger().info("Stop : vitesses remises à 0")

        # Entrée en Stop : remet la consigne à zéro (front montant seulement)
        elif self.robot_state == "Arret_Urgence" and previous != "Arret_Urgence":
            self.command_message = Twist()
            self.publisher.publish(Twist())
            self.get_logger().info("Arret_Urgence : vitesses remises à 0")

    def plc_state_callback(self, msg):
        previous = self.plc_state
        self.plc_state = msg.data

        # Entrée en Stop PLC : remet la consigne à zéro (front montant seulement)
        if self.plc_state == "Stop" and previous != "Stop":
            self.command_message = Twist()
            self.publisher.publish(Twist())
            self.get_logger().info("PLC Stop : vitesses remises à 0")

        # Entrée en arrêt d'urgence PLC : zéro immédiat
        if self.plc_state == "Arret_Urgence" and previous != "Arret_Urgence":
            self.command_message = Twist()
            self.publisher.publish(Twist())
            self.get_logger().warn("PLC urgence : vitesses remises à 0")

    def _read_key(self) -> str:
        """Vide tout le tampon clavier et retourne seulement la DERNIÈRE touche.
        Évite que les touches en auto-répétition s'empilent et continuent
        d'agir après qu'on les a relâchées."""
        if _saved_term_settings is None:
            return ""
        key = ""
        while select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
        return key

    def publish_command(self):
        last_key_pressed = self._read_key()

        if last_key_pressed in ["p", "o", "i", "u", "y"]:
            mapping = {
                "p": "Manuel",
                "o": "Autonome",
                "i": "Follower",
                "u": "Urgence",
                "y": "Fin",
            }
            self.publisher_state.publish(String(data=mapping[last_key_pressed]))
            return

        if self.robot_state == "Arret_Urgence":
            # On remet la commande à zéro (le tampon clavier est déjà vidé par _read_key)
            self.command_message = Twist()
            print("État d'urgence activé, les commandes de vitesse ne sont pas envoyées.")
            return

        # Chaque touche FIXE la vitesse de SON axe (pas d'accumulation),
        # sans toucher à l'autre axe -> on peut avancer et tourner en même temps.
        cmd = self.command_message
        if last_key_pressed == "w":
            cmd.linear.x += LINEAR_SPEED
        elif last_key_pressed == "s":
            cmd.linear.x += -LINEAR_SPEED
        elif last_key_pressed == "a":
            cmd.angular.z += ANGULAR_SPEED
        elif last_key_pressed == "d":
            cmd.angular.z += -ANGULAR_SPEED
        # elif last_key_pressed == "x":
        #     cmd.angular.z = 0.0  # arrête de tourner, garde la vitesse linéaire
        elif last_key_pressed == " ":
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.cmd = self.clip_speed(self.command_message)
        self.publisher.publish(self.cmd)
        if last_key_pressed:
            self.get_logger().info(f"Touche : {last_key_pressed}")

    def destroy_node(self):
        # 1. Toujours restaurer le terminal EN PREMIER, séparément du reste
        _restore_terminal()

        # 2. Ensuite, tenter de notifier la state machine (peut échouer si le
        #    contexte ROS est déjà fermé par Ctrl+C — ce n'est pas grave)
        if rclpy.ok():
            try:
                self.status_pub.publish(Bool(data=False))
                self.publisher.publish(Twist())  # arrêt du robot par sécurité
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    controller = None
    try:
        controller = KeyController()
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        _restore_terminal()
        if controller is not None:
            controller.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
