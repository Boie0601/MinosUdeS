#!/usr/bin/env python3
import atexit
import select
import sys
import termios
import time
import tty
from typing import Optional

import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import Twist  # pyright: ignore[reportMissingImports]
from rclpy.node import Node  # pyright: ignore[reportMissingImports]
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String, Bool

LINEAR_SPEED = 0.3   # m/s
ANGULAR_SPEED = 0.8  # rad/s

KEYMAP = {  # key: (linear.x, angular.z)
    'w': (LINEAR_SPEED, 0.0),
    's': (-LINEAR_SPEED, 0.0),
    'a': (0.0, ANGULAR_SPEED),
    'd': (0.0, -ANGULAR_SPEED),
}
STATE_KEYS = {
    'p': "Manuel",
    'o': "Autonome",
    'i': "Follower",
    'u': "Urgence",
    'y': "Fin",
    't': "Stop",
    'r': "Start",
}
# Time without a key before we consider it "released".
# Terminal auto-repeat has an initial delay (~0.25-0.5 s) before repeating.
# Raise this value if the robot stutters at the start of a press.
KEY_TIMEOUT = 0.15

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
            "Lancez ce noeud dans un terminal normal."
        )
        return
    try:
        _saved_term_settings = termios.tcgetattr(sys.stdin)
        atexit.register(_restore_terminal)
        tty.setcbreak(sys.stdin.fileno())
    except Exception as e:
        logger.warn(f"Terminal raw mode not available: {e}.")
        _saved_term_settings = None


class KeyController(Node):
    node_instance: Optional["KeyController"] = None

    def __init__(self):
        super().__init__("keyboard_controller")
        KeyController.node_instance = self

        self.publisher = self.create_publisher(Twist, "/cmd_vel_teleop", 1)
        self.publisher_sim = self.create_publisher(Twist, "/cmd_vel", 1)
        self.publisher_state = self.create_publisher(String, "/key_state", 1)

        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(Bool, "/manuel_active", latch_qos)
        self.status_pub.publish(Bool(data=True))

        self.robot_state = ""
        self.plc_state = ""
        self.create_subscription(String, "robot_state", self.robot_state_callback, 10)
        self.create_subscription(String, "plc_state", self.plc_state_callback, 10)

        self.last_key: Optional[str] = None
        self.last_key_time = 0.0
        self.was_moving = False

        _setup_terminal(self.get_logger())

        self.create_timer(0.05, self.update)  # 20 Hz, the only timer

        self.get_logger().info("Keyboard Controller started.")
        self.get_logger().info(
            "Hold W/A/S/D to move (releasing stops). SPACE: Stop. Ctrl+C: quit."
        )
        self.get_logger().info("Pour changer l'état de la machine à état utilisez:")
        self.get_logger().info(
            "P: Manuel, O: Automatique, I: Follower, U: Urgence, Y: Fin urgence, T: Stop, R: Start"
        )

    # ------------------------------------------------------------------
    def stop(self, reason: str = ""):
        """Reset the command and publish an explicit zero Twist."""
        self.last_key = None
        self.was_moving = False
        self.publisher.publish(Twist())
        if reason:
            self.get_logger().info(reason)

    def _on_state_change(self, new, previous, label):
        if new in ("Stop", "Arret_Urgence") and previous != new:
            self.stop(f"{label} {new} : vitesses remises à 0")

    def robot_state_callback(self, msg):
        previous, self.robot_state = self.robot_state, msg.data
        self._on_state_change(self.robot_state, previous, "Robot")

    def cmd_publisher(self):
        """/clock n'est publié que par le pont Gazebo : en simulation on publie
        sur /cmd_vel, sinon sur /cmd_vel_teleop (twist_mux du vrai robot)."""
        if self.count_publishers("/clock") > 0:
            return self.publisher_sim
        return self.publisher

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

    def update(self):
        key = self.read_key()
        now = time.monotonic()

        if key == '\x03':  # Ctrl+C in cbreak mode
            raise KeyboardInterrupt

        # State machine keys
        if key in STATE_KEYS:
            self.publisher_state.publish(String(data=STATE_KEYS[key]))
            self.get_logger().info(f"Etat demandé : {STATE_KEYS[key]}")
            return

        # Emergency: no speed command
        if self.robot_state == "Arret_Urgence" or self.plc_state == "Arret_Urgence":
            if self.was_moving:
                self.stop("Urgence : vitesses remises à 0")
            return

        if key == ' ':
            self.stop("SPACE : stop")
            return

        self.cmd = self.clip_speed(self.command_message)
        self.cmd_publisher().publish(self.cmd)
        if last_key_pressed:
            self.get_logger().info(f"Touche : {last_key_pressed}")

    def destroy_node(self):
        try:
            self.publisher.publish(Twist())
        except Exception:
            pass
        _restore_terminal()

        # 2. Ensuite, tenter de notifier la state machine (peut échouer si le
        #    contexte ROS est déjà fermé par Ctrl+C — ce n'est pas grave)
        if rclpy.ok():
            try:
                self.status_pub.publish(Bool(data=False))
                self.cmd_publisher().publish(Twist())  # arrêt du robot par sécurité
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
