"""Simplified state machine for the Gazebo simulation (no PLC).

Speaks the same topics as stateMach.py so the RViz panel works unchanged:
  /minos/state_request (panel buttons) -> /robot_state + /minos/state_info
  /minos/linear_speed_limit/request    -> /minos/linear_speed_limit + /speed_limit (Nav2)

There is no PLC to cut the motors, so the state is enforced with the twist_mux locks:
  /block_stop     = True in Start, Stop and Arret_Urgence (blocks every source)
  /block_autonome = True in Manuel (blocks Nav2 / student code)
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, String
from nav2_msgs.msg import SpeedLimit
from minos_interfaces.msg import StateInfo

from minos_hardware.config.constants import MIN_LINEAR_SPEED_LIMIT, MAX_LINEAR_SPEED_LIMIT


START = "Start"
ARRET_URGENCE = "Arret_Urgence"
AUTONOME = "Autonome"
MANUEL = "Manuel"
STOP = "Stop"


class SimStateMachine(Node):
    def __init__(self):
        super().__init__('robot_state_machine')
        self.state = START
        self.speed_limit = MAX_LINEAR_SPEED_LIMIT

        info_qos = QoSProfile(depth=1)
        info_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        info_qos.reliability = ReliabilityPolicy.RELIABLE

        self.state_pub = self.create_publisher(String, 'robot_state', 10)
        self.info_pub = self.create_publisher(StateInfo, '/minos/state_info', info_qos)
        self.block_stop_pub = self.create_publisher(Bool, '/block_stop', 10)
        self.block_autonome_pub = self.create_publisher(Bool, '/block_autonome', 10)

        self.speed_limit_pub = self.create_publisher(Float64, '/minos/linear_speed_limit', 10)
        self.speed_limit_info_pub = self.create_publisher(
            StateInfo, '/minos/linear_speed_limit/info', 10)
        self.nav2_speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)

        self.create_subscription(String, '/minos/state_request', self.panel_request_callback, 10)
        self.create_subscription(
            Float64, '/minos/linear_speed_limit/request', self.speed_limit_request_callback, 10)

        self.create_timer(1.0, self.publish_all)
        self.get_logger().info("Machine d'état SIMULÉE (sans PLC) prête, état: Start")

    # ---------------- publication ----------------
    def publish_all(self):
        self.state_pub.publish(String(data=self.state))
        self.block_stop_pub.publish(Bool(data=self.state in (START, STOP, ARRET_URGENCE)))
        self.block_autonome_pub.publish(Bool(data=self.state == MANUEL))
        self.publish_speed_limit()

    def publish_speed_limit(self):
        self.speed_limit_pub.publish(Float64(data=self.speed_limit))
        nav_limit = SpeedLimit()
        nav_limit.header.stamp = self.get_clock().now().to_msg()
        nav_limit.percentage = False
        nav_limit.speed_limit = self.speed_limit
        self.nav2_speed_limit_pub.publish(nav_limit)

    def _info(self, pub, kind, reason, requested=""):
        msg = StateInfo()
        msg.stamp = self.get_clock().now().to_msg()
        msg.kind = kind
        msg.state = self.state
        msg.requested = requested
        msg.reason = reason
        pub.publish(msg)

    def _refuse(self, requested, reason):
        self.get_logger().error(reason)
        self._info(self.info_pub, StateInfo.KIND_REFUSED, reason, requested)

    def _transition(self, to_state):
        self.get_logger().info(f"Transition : {self.state} -> {to_state}")
        self.state = to_state
        self.publish_all()

    # ---------------- panneau RViz ----------------
    def panel_request_callback(self, msg):
        requested = msg.data.strip()
        self.get_logger().info(f"Interface : demande -> {requested}")

        if requested == self.state:
            self.get_logger().info(f"Déjà à l'état {self.state}")
        elif requested in (AUTONOME, MANUEL):
            if self.state == ARRET_URGENCE:
                self._refuse(requested, "Refusé : arrêt d'urgence actif.")
            elif self.state == STOP:
                self._refuse(requested, f"Transition impossible: {STOP} -> {requested}")
            else:
                self._transition(requested)
        elif requested == START:
            self._transition(START)  # aussi Fin_Urgence
        elif requested == STOP:
            if self.state == ARRET_URGENCE:
                self._refuse(STOP, "Refusé : Stop impossible pendant l'urgence, faire Start.")
            else:
                self._transition(STOP)
        elif requested == ARRET_URGENCE:
            reason = "Bouton ARRÊT D'URGENCE du panneau RViz"
            self._transition(ARRET_URGENCE)
            self._info(self.info_pub, StateInfo.KIND_EMERGENCY, reason)
        elif requested == "Cancel":
            pass  # pas de PLC, donc jamais de demande en attente
        else:
            self._refuse("UNKNOWN", f"Demande panneau inconnue: '{requested}'")

    # ---------------- limite de vitesse ----------------
    def speed_limit_request_callback(self, msg):
        requested = f"speed_limit:{msg.data:.17g}"
        if not math.isfinite(msg.data) or not MIN_LINEAR_SPEED_LIMIT <= msg.data <= MAX_LINEAR_SPEED_LIMIT:
            reason = f"Limite de vitesse invalide: {msg.data}"
        elif self.state == ARRET_URGENCE and msg.data > self.speed_limit:
            reason = "Augmentation de la limite refusée pendant l'arrêt d'urgence."
        else:
            self.speed_limit = msg.data
            self.publish_speed_limit()
            return
        self.get_logger().error(reason)
        self._info(self.speed_limit_info_pub, StateInfo.KIND_REFUSED, reason, requested)


def main(args=None):
    rclpy.init(args=args)
    node = SimStateMachine()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
