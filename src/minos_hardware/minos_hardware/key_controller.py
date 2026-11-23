#!/usr/bin/env python3
import atexit
import math
import select
import sys
import termios
import time
import tty
from typing import Optional

import rclpy  # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import Twist  # pyright: ignore[reportMissingImports]
from rclpy.node import Node  # pyright: ignore[reportMissingImports]
from rclpy.qos import QoSProfile, DurabilityPolicy  # Pour le Transient Local
from std_msgs.msg import String, Bool, Float64
from minos_interfaces.msg import StateInfo

from minos_hardware.config.constants import MIN_LINEAR_SPEED_LIMIT, MAX_LINEAR_SPEED_LIMIT

LINEAR_SPEED = 0.2  # m/s
MAX_LINEAR_SPEED = MAX_LINEAR_SPEED_LIMIT  # m/s
SPEED_LIMIT_STEP = 0.05  # m/s
SPEED_LIMIT_TIMEOUT = 3.0  # seconds
# À CONFIRMER ON VEUT QUOI
ANGULAR_SPEED = 0.3  # rad/s

DT = 0.1  # s, période du timer de publication
ACC_MAX_LIN = 0.2  # m/s²
ACC_MAX_ANG = 0.2  # rad/s²


def _ramp(current: float, target: float, max_step: float) -> float:
    """Rapproche current de target d'au plus max_step, sans jamais le dépasser."""
    return current + max(-max_step, min(max_step, target - current))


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

        self.publisher = self.create_publisher(Twist, "/cmd_vel_teleop", 1)
        self.publisher_sim = self.create_publisher(Twist, "/cmd_vel", 1)
        self.publisher_state = self.create_publisher(String, "/key_state", 1)
        self.speed_limit_request_pub = self.create_publisher(
            Float64, "/minos/linear_speed_limit/request", 10)
        self.speed_limit_sub = self.create_subscription(
            Float64, "/minos/linear_speed_limit", self.speed_limit_callback, 10)
        self.speed_limit = None
        self.speed_limit_received_at = None
        self.speed_limit_requested = None
        self.speed_limit_requested_at = None

        # QoS pour que le message soit conservé (Transient Local)
        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.speed_info_sub = self.create_subscription(
            StateInfo, "/minos/linear_speed_limit/info", self.speed_info_callback, 10)

        # Publisher pour notifier la State Machine
        self.status_pub = self.create_publisher(Bool, "/manuel_active", latch_qos)
        self.status_pub.publish(Bool(data=True))

        # Abonnement pour l'urgence venant du PLC
        self.subscription_robot_state = self.create_subscription(
            String, "robot_state", self.robot_state_callback, 10
        )
        self.robot_state = ""

        self.target = Twist()  # consigne choisie au clavier
        self.command_message = Twist()  # commande publiée, rampée vers la consigne
        self.create_timer(DT, self.publish_command)

        _setup_terminal(self.get_logger())

        self.get_logger().info("Keyboard Controller started.")
        self.get_logger().info("Use WASD to move. Space to stop. Ctrl+C to quit.")
        self.get_logger().info(
            "+/= : augmenter la limite de vitesse; - : diminuer la limite de 0.05 m/s."
        )
        self.get_logger().info(
            "W: Forward, S: Backward, A: Turn Left, D: Turn Right, "
            "X: Stop turning, SPACE: Stop"
        )
        self.get_logger().info("Pour changer l'état de la machine à état utilisez:")
        self.get_logger().info(
            "P: Manuel, O: Automatique, U: Urgence, Y: Fin urgence, T: Stop, R: Start"
        )

    def clip_speed(self, cmd: Twist) -> Twist:
        cmd.linear.x = min(max(cmd.linear.x, -MAX_LINEAR_SPEED), MAX_LINEAR_SPEED)
        cmd.angular.z = min(max(cmd.angular.z, -ANGULAR_SPEED), ANGULAR_SPEED)
        return cmd

    def robot_state_callback(self, msg):
        self.robot_state = msg.data

    def speed_limit_callback(self, msg):
        if not math.isfinite(msg.data) or not MIN_LINEAR_SPEED_LIMIT <= msg.data <= MAX_LINEAR_SPEED_LIMIT:
            self.get_logger().error(f"Limite de vitesse reçue invalide: {msg.data}")
            return
        previous = self.speed_limit
        self.speed_limit = msg.data
        self.speed_limit_received_at = time.monotonic()
        if self.speed_limit_requested is not None and math.isclose(
            msg.data, self.speed_limit_requested, abs_tol=0.0001
        ):
            self.speed_limit_requested = None
            self.speed_limit_requested_at = None
            self.get_logger().info(f"Limite de vitesse confirmée: {msg.data:.2f} m/s")
        elif previous != msg.data:
            self.get_logger().info(f"Limite de vitesse actuelle: {msg.data:.2f} m/s")

    def check_speed_limit_timeout(self):
        if self.speed_limit_requested_at is not None and (
            time.monotonic() - self.speed_limit_requested_at > SPEED_LIMIT_TIMEOUT
        ):
            self.speed_limit_requested = None
            self.speed_limit_requested_at = None
            self.get_logger().warning("Limite de vitesse non confirmée par le PLC.")

    def speed_info_callback(self, msg):
        if msg.kind != StateInfo.KIND_REFUSED or not msg.requested.startswith("speed_limit:"):
            return
        try:
            limit = float(msg.requested[len("speed_limit:"):])
        except ValueError:
            self.get_logger().error(f"Refus de limite invalide: {msg.requested}")
            return
        if self.speed_limit_requested is not None and math.isclose(
            limit, self.speed_limit_requested, abs_tol=0.0001
        ):
            self.speed_limit_requested = None
            self.speed_limit_requested_at = None
            self.get_logger().warning(f"Limite de vitesse refusée: {msg.reason}")

    def request_speed_limit_change(self, direction):
        if self.speed_limit_received_at is None or (
            time.monotonic() - self.speed_limit_received_at > SPEED_LIMIT_TIMEOUT
        ):
            self.get_logger().warning("Limite indisponible: PLC hors ligne ou non disponible.")
            return
        if self.speed_limit_requested is not None and direction > 0:
            self.get_logger().warning("Attendez la confirmation de la limite demandée.")
            return
        base = self.speed_limit
        if self.speed_limit_requested is not None:
            base = min(base, self.speed_limit_requested)
        limit = round(base + direction * SPEED_LIMIT_STEP, 2)
        limit = max(MIN_LINEAR_SPEED_LIMIT, min(MAX_LINEAR_SPEED_LIMIT, limit))
        if math.isclose(limit, base, abs_tol=0.0001):
            self.get_logger().info(f"Limite déjà à {limit:.2f} m/s.")
            return
        self.speed_limit_requested = limit
        self.speed_limit_requested_at = time.monotonic()
        self.speed_limit_request_pub.publish(Float64(data=limit))
        self.get_logger().info(f"Limite demandée: {limit:.2f} m/s; attente de confirmation.")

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

    def cmd_publisher(self):
        """/clock n'est publié que par le pont Gazebo : en simulation on publie
        sur /cmd_vel, sinon sur /cmd_vel_teleop (twist_mux du vrai robot)."""
        if self.count_publishers("/clock") > 0:
            return self.publisher_sim
        return self.publisher

    def publish_command(self):
        last_key_pressed = self._read_key()
        self.check_speed_limit_timeout()

        if last_key_pressed in ("+", "=", "-"):
            self.request_speed_limit_change(-1 if last_key_pressed == "-" else 1)

        if last_key_pressed in ("p", "o", "u", "y", "t", "r"):
            mapping = {
                "p": "Manuel",
                "o": "Autonome",
                "u": "Urgence",
                "y": "Fin",
                "t": "Stop",
                "r": "Start",
            }

            if last_key_pressed == "r":
                self.target = Twist()
                self.command_message = Twist()
                self.cmd_publisher().publish(self.command_message)

            self.publisher_state.publish(String(data=mapping[last_key_pressed]))
            return

        if self.robot_state == "Arret_Urgence":
            # On remet la commande à zéro (le tampon clavier est déjà vidé par _read_key)
            self.target = Twist()
            self.command_message = Twist()
            print("État d'urgence activé, les commandes de vitesse ne sont pas envoyées.")
            return

        # Chaque touche ajuste la consigne de son axe sans toucher à l'autre.
        target = self.target
        if last_key_pressed == "w":
            target.linear.x += LINEAR_SPEED
        elif last_key_pressed == "s":
            target.linear.x += -LINEAR_SPEED
        elif last_key_pressed == "a":
            target.angular.z += ANGULAR_SPEED
        elif last_key_pressed == "d":
            target.angular.z += -ANGULAR_SPEED
        # elif last_key_pressed == "x":
        #     target.angular.z = 0.0  # arrête de tourner, garde la vitesse linéaire
        elif last_key_pressed == " ":
            # Arrêt immédiat, sans rampe (sécurité)
            self.target = Twist()
            self.command_message = Twist()
        self.clip_speed(self.target)

        # Rampe d'accélération : la commande publiée suit la consigne à accélération bornée
        cmd = self.command_message
        cmd.linear.x = _ramp(cmd.linear.x, self.target.linear.x, ACC_MAX_LIN * DT)
        cmd.angular.z = _ramp(cmd.angular.z, self.target.angular.z, ACC_MAX_ANG * DT)

        self.cmd_publisher().publish(cmd)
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
