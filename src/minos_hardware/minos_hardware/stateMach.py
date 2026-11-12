import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from std_msgs.msg import String
from std_msgs.msg import Bool, Float64
from geometry_msgs.msg import TwistStamped, Twist
from sensor_msgs.msg import Joy
from minos_interfaces.msg import MotorState, StateInfo
from sensor_msgs.msg import Image
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from minos_hardware.config.constants import MIN_LINEAR_SPEED_LIMIT, MAX_LINEAR_SPEED_LIMIT


class RobotStateMachine(Node): # Hérite de Node
    # Constantes d'état
    START = "Start"
    ARRET_URGENCE = "Arret_Urgence"
    AUTONOME = "Autonome"
    MANUEL = "Manuel"
    STOP = "Stop"

    def __init__(self):
        super().__init__('robot_state_machine')
        self.current_state = self.START

        self.publisher_ = self.create_publisher(String, 'robot_state', 10)
        self.cmd_vel_publisher = self.create_publisher(Twist, 'cmd_vel_state_mach', 10)
        self.lock_emergency_stop = self.create_publisher(Bool, '/emergency_stop_2', 10)
        self.lock_block_stop = self.create_publisher(Bool, '/block_stop', 10)
        self.lock_autonome = self.create_publisher(Bool, '/block_autonome', 10)

        info_qos = QoSProfile(depth=1)
        info_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        info_qos.reliability = ReliabilityPolicy.RELIABLE
        self.info_pub = self.create_publisher(StateInfo, '/minos/state_info', info_qos)
        self.last_emergency_reason = ""

        self.approved_speed_limit = None
        self.applied_speed_limit = None
        self.speed_limit_pub = self.create_publisher(
            Float64, '/minos/linear_speed_limit/approved', 10)
        self.speed_limit_info_pub = self.create_publisher(
            StateInfo, '/minos/linear_speed_limit/info', 10)
        self.speed_limit_request_sub = self.create_subscription(
            Float64, '/minos/linear_speed_limit/request', self.speed_limit_request_callback, 10)
        self.speed_limit_feedback_sub = self.create_subscription(
            Float64, '/minos/linear_speed_limit', self.speed_limit_feedback_callback, 10)
        self.speed_limit_timer = self.create_timer(1.0, self.publish_approved_speed_limit)

        # Demande de mode (Autonome/Manuel) en attente que le PLC soit en Start (un seul slot)
        self.pending_target = None
        self.pending_deadline = None
        self.pending_timeout_sec = 10.0

        #Pour publier l'état de la machine à été a un fréquence voulu
        self.timer = self.create_timer(1.0, self.publish_current_state)

        # Pour ne pas répéter le même bouton de manette plusieurs fois
        self.last_buttons_state = [0] * 20

        self.msg_l = MotorState()
        self.msg_r = MotorState()

        # ----- Surveillance moteurs -----
        self.left_motor_received = False
        self.right_motor_received = False

        # ----- Surveillance caméra -----
        self.camera_received = False
        self.start_time = self.get_clock().now()

        self.last_camera_msg_time = self.get_clock().now()
        self.camera_timeout_sec = 0.5

        # ----- Surveillance lidar -----
        self.lidar_received = False

        self.last_lidar_msg_time = self.get_clock().now()
        self.lidar_timeout_sec = 0.5

        self.health_timer = self.create_timer(
            0.1,
            self.check_system_health
        )

        self.subscription_emergency = self.create_subscription(
            Bool,
            'emergency_stop',
            self.emergency_callback,
            10)

        self.plc_state_str = None  # inconnu tant que le PLC n'a rien envoyé

        plc_qos = QoSProfile(depth=1)
        plc_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        plc_qos.reliability = ReliabilityPolicy.RELIABLE

        self.plc_state = self.create_subscription(
            String,
            'plc_state',
            self.plc_state_callback,
            plc_qos)

        self.subscription_left_motor = self.create_subscription(
            MotorState,
            'motor_left_state',
            self.motor_left_callback,
            10)

        self.subscription_right_motor = self.create_subscription(
            MotorState,
            'motor_right_state',
            self.motor_right_callback,
            10)

        self.camera_sub = self.create_subscription(
            Image,
            "/camera/camera/color/image_raw",
            self.camera_callback,
            10)

        self.lidar_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self.lidar_callback,
            10
        )
        
        self.subscription_twist = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.twist_callback,
            10)

        self.subscription_joy = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10)

        self.subscription_key = self.create_subscription(
            String,
            '/key_state',
            self.key_state_callback,
            10)

        # Requêtes d'état venant du panneau RViz (minos_rviz_panel)
        self.subscription_panel = self.create_subscription(
            String,
            '/minos/state_request',
            self.panel_request_callback,
            10)

        qos_profile = QoSProfile(depth=1)
        qos_profile.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.subscription_manuel = self.create_subscription(
            Bool,
            '/manuel_active',
            self.manuel_active_callback,
            qos_profile)

        self.get_logger().info("Machine d'État en attente de commandes sur /robot_command...")
        self.get_logger().info("Machine d'État en attente de commandes sur /emergency_stop...")

    
    def _publish_info(self, kind: int, text: str, requested: str = ""):
        msg = StateInfo()
        msg.stamp = self.get_clock().now().to_msg()
        msg.kind = kind
        msg.state = self.current_state
        msg.requested = requested
        msg.reason = text
        self.info_pub.publish(msg)

    def publish_approved_speed_limit(self):
        if self.approved_speed_limit is not None:
            self.speed_limit_pub.publish(Float64(data=self.approved_speed_limit))

    def speed_limit_feedback_callback(self, msg):
        if not math.isfinite(msg.data) or not MIN_LINEAR_SPEED_LIMIT <= msg.data <= MAX_LINEAR_SPEED_LIMIT:
            self.get_logger().error(f"Limite appliquée invalide: {msg.data}")
            return
        self.applied_speed_limit = msg.data
        if self.approved_speed_limit is None:
            self.approved_speed_limit = msg.data
            self.get_logger().info(f"Limite de vitesse synchronisée: {msg.data:.2f} m/s")
            self.publish_approved_speed_limit()
        elif self.current_state == self.ARRET_URGENCE and msg.data < self.approved_speed_limit:
            self.approved_speed_limit = msg.data
            self.publish_approved_speed_limit()

    def refuse_speed_limit(self, requested, reason):
        self.get_logger().error(reason)
        msg = StateInfo()
        msg.stamp = self.get_clock().now().to_msg()
        msg.kind = StateInfo.KIND_REFUSED
        msg.state = self.current_state
        msg.requested = requested
        msg.reason = reason
        self.speed_limit_info_pub.publish(msg)

    def speed_limit_request_callback(self, msg):
        requested = f"speed_limit:{msg.data:.17g}"
        if not math.isfinite(msg.data) or not MIN_LINEAR_SPEED_LIMIT <= msg.data <= MAX_LINEAR_SPEED_LIMIT:
            self.refuse_speed_limit(requested, f"Limite de vitesse invalide: {msg.data}")
        elif self.approved_speed_limit is None:
            self.refuse_speed_limit(requested, "Limite de vitesse non synchronisée avec le PLC.")
        elif (self.current_state == self.ARRET_URGENCE and
              msg.data > min(self.approved_speed_limit, self.applied_speed_limit)):
            self.refuse_speed_limit(requested, "Augmentation de la limite refusée pendant l'arrêt d'urgence.")
        else:
            self.approved_speed_limit = msg.data
            self.get_logger().info(f"Limite de vitesse approuvée: {msg.data:.2f} m/s")
            self.publish_approved_speed_limit()

    def _plc_ready(self):
        return self.plc_state_str == "Start"

    def _request_mode(self, target):
        if self.current_state == self.ARRET_URGENCE:
            self._refuse(target, f"Refusé : arrêt d'urgence actif ({self.last_emergency_reason}).")
        elif self.current_state == self.STOP:
            self._refuse(target)
        elif self.current_state == target:
            self._clear_pending("déjà dans cet état")
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        elif self._plc_ready():
            self._clear_pending("remplacée")
            self._transition(target)
        elif self.plc_state_str in (None, "Arret_Urgence", "Stop"):
            self._refuse(target, f"Refusé : PLC en état {self.plc_state_str}.")
        else:
            # un seul slot : une nouvelle demande remplace l'ancienne
            self.pending_target = target
            self.pending_deadline = self.get_clock().now() + Duration(seconds=self.pending_timeout_sec)
            text = f"En attente du PLC Start -> {target}"
            self.get_logger().info(text)
            self._publish_info(StateInfo.KIND_PENDING, text, requested=target)

    def _clear_pending(self, why):
        if self.pending_target is None:
            return
        target = self.pending_target
        self.pending_target = None
        self.pending_deadline = None
        text = f"Demande {target} annulée ({why})"
        self.get_logger().info(text)
        self._publish_info(StateInfo.KIND_CANCELLED, text, requested=target)

    def _refuse(self, to_state: str, reason: str = None):
        text = reason or f"Transition impossible: {self.current_state} -> {to_state}"
        self.get_logger().error(text)
        self._publish_info(StateInfo.KIND_REFUSED, text, requested=to_state)

    def emergency_callback(self, msg):
        if msg.data:
            self.Urgence("Signal arret d'urgence reçu du plc")

    def plc_state_callback(self, msg):
        new_state = msg.data
        previous = self.plc_state_str
        self.plc_state_str = new_state

        if new_state == previous:
            return
        self.get_logger().info(f"PLC State: {previous} -> {new_state}")

        # Exécute la demande en attente sur le front "PLC entre en Start", garde revérifiée
        if new_state == "Start" and self.pending_target:
            target = self.pending_target
            self.pending_target = None
            self.pending_deadline = None
            if self.current_state in (self.START, self.AUTONOME, self.MANUEL):
                self._transition(target)
            else:
                self._publish_info(StateInfo.KIND_CANCELLED,
                                   f"Demande {target} annulée ({self.current_state})",
                                   requested=target)

        # PLC entre en urgence -> état neutre Start (pas Urgence, le PLC attend notre reset)
        if new_state == "Arret_Urgence":
            if self.current_state != self.ARRET_URGENCE:
                self.get_logger().warn("PLC en urgence -> Arret_Urgence")
                self.Urgence("PLC en état Arret_Urgence")

        # PLC passe en Stop -> la machine d'état suit
        elif new_state == "Stop":
            if self.current_state not in (self.STOP, self.ARRET_URGENCE):
                self.get_logger().warn("PLC en Stop -> Stop")
                self.Stop()

        # PLC quitte Stop -> on reprend, on_enter_Start
        elif new_state in ("Start", "Idle"):
            if self.current_state == self.STOP:
                self.get_logger().info("PLC sorti de Stop -> reprise")
                self.Start()

    def motor_left_callback(self, msg):
        self.msg_l = msg
        self.left_motor_received = True

    def motor_right_callback(self, msg):
        self.msg_r = msg
        self.right_motor_received = True

    def camera_callback(self, msg):

        if len(msg.data) == 0:
            self.get_logger().error("Image caméra vide")
            self.Urgence("Image caméra vide")
            return

        if msg.width == 0 or msg.height == 0:
            self.get_logger().error(f"Image invalide : {msg.width}x{msg.height}")
            self.Urgence(f"Image caméra invalide : {msg.width}x{msg.height}")
            return

        self.camera_received = True
        self.last_camera_msg_time = self.get_clock().now()


    def lidar_callback(self, msg):
        if len(msg.ranges) == 0 or msg.angle_increment == 0.0:
            self.get_logger().error("Scan lidar invalide")
            self.Urgence("Scan lidar invalide")
            return

        self.lidar_received = True
        self.last_lidar_msg_time = self.get_clock().now()



    def twist_callback(self, msg):
        if self.current_state == self.ARRET_URGENCE:
            """self.get_logger().error(
                " Commande de vitesse non envoyé, état d'urgence active")"""

        elif self.current_state == self.STOP:
            """self.get_logger().error(
                " Commande de vitesse non envoyé, état stop active")"""

        elif self.current_state == self.START:
            """self.get_logger().error(
                " Commande de vitesse non envoyé, état start active")"""

        elif self.plc_state_str != "Start":
            # "Start" = PLC en état 2
            """self.get_logger().error(
                f" Commande de vitesse bloquée, PLC pas prêt (état PLC: {self.plc_state_str})",
                throttle_duration_sec=1.0)"""

        else:
            new_msg = Twist()
            new_msg.linear.x = msg.linear.x
            new_msg.angular.z = msg.angular.z
            self.cmd_vel_publisher.publish(new_msg)
            """self.get_logger().info(
                f" Envoi -> Lin: {new_msg.linear.x:.2f} m/s | Ang: {new_msg.angular.z:.2f} rad/s")"""
            
    def joy_callback(self, msg):
        if len(self.last_buttons_state) < len(msg.buttons):
            self.last_buttons_state = [0] * len(msg.buttons)

        if msg.buttons[0] == 1 and self.last_buttons_state[0] == 0:
            self.get_logger().info("Bouton A")
            self.Auto()

        if msg.buttons[1] == 1 and self.last_buttons_state[1] == 0:
            self.get_logger().info("Bouton B")
            self.Joy()

        if msg.buttons[8] == 1 and self.last_buttons_state[8] == 0:
            self.get_logger().info("Bouton Xbox (Logo)")
            self.Urgence("Arret d'urgence depuis la manette")

        if msg.buttons[7] == 1 and self.last_buttons_state[7] == 0:
            self.get_logger().info("Bouton Start")
            self.Fin_Urgence()

        # Mets à jour l'état précédent pour le prochain message
        self.last_buttons_state = list(msg.buttons)

    def key_state_callback(self, msg):
        if msg.data == "Manuel":
            self.get_logger().info("Bouton p")
            self.Joy()

        if msg.data == "Autonome":
            self.get_logger().info("Bouton o")
            self.Auto()

        if msg.data == "Urgence":
            self.get_logger().info("Bouton u")
            self.Urgence("Arret d'urgence depuis le clavier")

        if msg.data == "Fin":
            self.get_logger().info("Bouton y")
            self.Fin_Urgence()

        if msg.data == "Stop":
            self.get_logger().info("Bouton t")
            self.Stop()

        if msg.data == "Start":
            self.get_logger().info("Bouton r")
            self._clear_pending("annulée par l'opérateur")
            self.Fin()

    def panel_request_callback(self, msg):
        requested = msg.data.strip()
        self.get_logger().info(f"Interface : demande -> {requested}")

        if requested == self.AUTONOME:
            self.Auto()
        elif requested == self.MANUEL:
            self.Joy()
        elif requested == self.ARRET_URGENCE:
            self.Urgence("Bouton ARRÊT D'URGENCE du panneau RViz")
        elif requested == "Cancel":
            self._clear_pending("annulée par l'opérateur")
        elif requested == self.START:
            self._clear_pending("annulée par l'opérateur")
            if self.current_state == self.ARRET_URGENCE:
                self.Fin_Urgence()
            else:
                self.Fin()
        elif requested == self.STOP:
            self.Stop()
        else:
            self._refuse("UNKNOWN", f"Demande panneau inconnue: '{requested}'")

    def check_system_health(self):
        if self.pending_target and self.get_clock().now() > self.pending_deadline:
            self._refuse(self.pending_target, "Timeout : PLC pas en état Start")
            self._clear_pending("timeout")

        startup_delay = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9

        if startup_delay < 3.0:
            return

        # Évite de repasser sans arrêt en urgence
        if self.current_state == self.ARRET_URGENCE:
            return

        #
        # ---------- MOTEUR GAUCHE ----------
        #
        if self.left_motor_received and self.msg_l.can_id == 0:
            self.get_logger().error(f"Perte moteur gauche : L={self.msg_l.can_id}")
            self.Urgence("Perte moteur gauche (can_id=0)")
            return

        #
        # ---------- MOTEUR DROIT ----------
        #
        if self.right_motor_received and self.msg_r.can_id == 0:
            self.get_logger().error(f"Perte moteur droit : R={self.msg_r.can_id}")
            self.Urgence("Perte moteur droit (can_id=0)")
            return

        #
        # ---------- CAMERA : plus d'images ----------
        #
        if self.camera_received:
            elapsed = (self.get_clock().now() - self.last_camera_msg_time).nanoseconds / 1e9
            if elapsed > self.camera_timeout_sec:
                self.get_logger().error(f"Timeout caméra : {elapsed:.2f}s")
                self.Urgence(f"Aucune image de la caméra")
                return

        #
        # ---------- LIDAR ----------
        #


        if self.lidar_received:
            elapsed = (self.get_clock().now() - self.last_lidar_msg_time).nanoseconds / 1e9
            if elapsed > self.lidar_timeout_sec:
                self.get_logger().error(f"Timeout lidar : {elapsed:.2f}s")
                self.Urgence(f"Aucune donnee du lidar")
                return

    def publish_current_state(self):
        msg = String()
        msg.data = self.current_state
        self.publisher_.publish(msg)
        self._set_stop_lock(self.current_state in (self.START, self.STOP))
        
    def _set_stop_lock(self, locked: bool):
        msg = Bool()
        msg.data = locked
        self.lock_block_stop.publish(msg)
    
    def manuel_active_callback(self, msg):
        if self.current_state == self.START and msg.data is True:
            self.get_logger().info("Signal manuel reçu.")
            self.Joy()

    def _transition(self, to_state):
        if to_state in (self.ARRET_URGENCE, self.STOP):
            self._clear_pending(to_state)
        source_id = self.current_state
        self.current_state = to_state
        
        # 1. Déclenchement automatique des fonctions on_enter_...
        callback_name = f"on_enter_{to_state}"
        if hasattr(self, callback_name):
            # On crée un petit objet factice pour simuler la 'source'
            source_mock = type('obj', (object,), {'id': source_id})
            getattr(self, callback_name)(source_mock)

        # 2. Log ROS 2
        self.get_logger().info(f"Transition effectuée : {source_id} -> {to_state}")

        # 3. Publication immédiate sur le topic
        self.publish_current_state()

    # --- Transitions (Tes méthodes existantes) ---
    def Start(self):
        if self.current_state == self.STOP:
            self._transition(self.START)
        elif self.current_state == self.START:
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        elif self.current_state == self.ARRET_URGENCE:
            self._refuse(self.START, "Refusé : arrêt d'urgence actif. Utiliser Fin_Urgence.")
        else:
            self._refuse(self.START)

    def Auto(self):
        self._request_mode(self.AUTONOME)

    def Joy(self):
        self._request_mode(self.MANUEL)

    def Fin(self):
        self._clear_pending("Fin")
        if self.current_state in (self.AUTONOME, self.MANUEL, self.STOP):
            self._transition(self.START)
        elif self.current_state == self.START:
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        elif self.current_state == self.ARRET_URGENCE:
            self._refuse(self.START, "Refusé : utiliser Fin_Urgence pour sortir de l'urgence.")
        else:
            self._refuse(self.START)


    def Urgence(self, reason="Cause inconnue"):
        if self.current_state == self.ARRET_URGENCE:
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        else:
            self.last_emergency_reason = reason
            self._transition(self.ARRET_URGENCE)
            

    def Fin_Urgence(self):
        if self.current_state == self.ARRET_URGENCE:
            self._transition(self.START)
        else:
            self._refuse(self.START, f"Transition impossible: {self.current_state} -> START (Fin_Urgence)")


    def Stop(self):
        if self.current_state != self.STOP and self.current_state != self.ARRET_URGENCE:
            self._transition(self.STOP)
        elif self.current_state == self.ARRET_URGENCE:
            self._refuse(self.STOP, "Refusé : Stop impossible pendant l'urgence, faire Start.")
        else:
            self.get_logger().info("Déjà en Stop")


    def on_enter_Manuel(self, event):
        self.get_logger().info("Mode on_enter_Manuel activé")
        self._set_stop_lock(False)
        msg = Bool(); msg.data = True
        self.lock_autonome.publish(msg)

    def on_enter_Autonome(self, event):
        self.get_logger().info("Mode AUTONOME activé")
        self._set_stop_lock(False)
        msg = Bool()
        msg.data = False
        self.lock_autonome.publish(msg)

    def on_enter_Start(self, source):
        if source.id == self.ARRET_URGENCE:
            self.get_logger().warn("URGENCE fini!")
            msg = Bool()
            msg.data = False
            self.lock_emergency_stop.publish(msg)
        self._set_stop_lock(True)
        self.get_logger().info("Mode Start activé")

    def on_enter_Stop(self, event):
        self.get_logger().info("Mode Stop activé")
        self._set_stop_lock(True)


    def on_enter_Arret_Urgence(self, source):
        if self.approved_speed_limit is not None and self.applied_speed_limit is not None:
            self.approved_speed_limit = min(self.approved_speed_limit, self.applied_speed_limit)
            self.publish_approved_speed_limit()
        self.get_logger().warn(f"URGENCE depuis {source.id} : {self.last_emergency_reason}")
        self._publish_info(StateInfo.KIND_EMERGENCY, self.last_emergency_reason)
        msg = Bool()
        msg.data = True
        self.lock_emergency_stop.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
