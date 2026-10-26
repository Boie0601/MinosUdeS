import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped, Twist
from sensor_msgs.msg import Joy
from minos_interfaces.msg import MotorState
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy


class RobotStateMachine(Node): # Hérite de Node
    # Constantes d'état
    START = "Start"
    ARRET_URGENCE = "Arret_Urgence"
    AUTONOME = "Autonome"
    MANUEL = "Manuel"
    SUIVEUR = "Suiveur"
    STOP = "Stop"

    def __init__(self):
        super().__init__('robot_state_machine')
        self.current_state = self.START

        self.publisher_ = self.create_publisher(String, 'robot_state', 10)
        self.cmd_vel_publisher = self.create_publisher(Twist, 'cmd_vel_state_mach', 10)
        self.lock_emergency_stop = self.create_publisher(Bool, '/emergency_stop_2', 10)
        self.lock_block_stop = self.create_publisher(Bool, '/block_stop', 10)
        self.lock_autonome = self.create_publisher(Bool, '/block_autonome', 10)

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

        self.last_camera_msg_time = self.get_clock().now()
        self.camera_timeout_sec = 0.2

        # ----- Surveillance diagnostics caméra -----
        self.camera_diagnostic_ok = True

        # ----- Surveillance lidar -----
        self.lidar_received = False

        self.last_lidar_msg_time = self.get_clock().now()
        self.lidar_timeout_sec = 0.2

        self.health_timer = self.create_timer(
            0.1,
            self.check_system_health
        )

        self.manuel_signal_consumed = False
        self.last_mode_before_stop = self.START 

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

        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self.diagnostics_callback,
            10
        )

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

    def emergency_callback(self, msg):
        if msg.data:
            self.Urgence()

    def plc_state_callback(self, msg):
        new_state = msg.data
        previous = self.plc_state_str
        self.plc_state_str = new_state

        if new_state == previous:
            return
        self.get_logger().info(f"PLC State: {previous} -> {new_state}")

        # PLC entre en urgence -> état neutre Start (pas Urgence, le PLC attend notre reset)
        if new_state == "Arret_Urgence":
            if self.current_state != self.START:
                self.get_logger().warn("PLC en urgence -> Start")
                self._transition(self.START)

        # PLC passe en Stop -> la machine d'état suit
        elif new_state == "Stop":
            if self.current_state not in (self.STOP, self.ARRET_URGENCE):
                self.get_logger().warn("PLC en Stop -> Stop")
                self.Stop()

        # PLC quitte Stop -> on reprend, on_enter_Start restaure le dernier mode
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
            #self.Urgence()
            return

        if msg.width == 0 or msg.height == 0:
            self.get_logger().error(
                f"Image invalide : {msg.width}x{msg.height}"
            )
            #self.Urgence()
            return

        self.camera_received = True
        self.last_camera_msg_time = self.get_clock().now()

    def diagnostics_callback(self, msg):
        for status in msg.status:

            if "RealSense" in status.name:

                if status.level == DiagnosticStatus.ERROR:
                    self.camera_diagnostic_ok = False
                    return

        self.camera_diagnostic_ok = True

    def lidar_callback(self, msg):
        if len(msg.ranges) == 0 or msg.angle_increment == 0.0:

            self.get_logger().error(
                "Scan lidar invalide"
            )

            #self.Urgence()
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
            self.get_logger().info(
                f" Envoi -> Lin: {new_msg.linear.x:.2f} m/s | Ang: {new_msg.angular.z:.2f} rad/s")
            
    def joy_callback(self, msg):
        if len(self.last_buttons_state) < len(msg.buttons):
            self.last_buttons_state = [0] * len(msg.buttons)

        if msg.buttons[0] == 1 and self.last_buttons_state[0] == 0:
            self.get_logger().info("Bouton A")
            self.Auto()

        if msg.buttons[1] == 1 and self.last_buttons_state[1] == 0:
            self.get_logger().info("Bouton B")
            self.Joy()

        if msg.buttons[2] == 1 and self.last_buttons_state[2] == 0:
            self.get_logger().info("Bouton X")
            self.Follower()

        if msg.buttons[8] == 1 and self.last_buttons_state[8] == 0:
            self.get_logger().info("Bouton Xbox (Logo)")
            self.Urgence()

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

        if msg.data == "Follower":
            self.get_logger().info("Bouton i")
            self.Follower()

        if msg.data == "Urgence":
            self.get_logger().info("Bouton u")
            self.Urgence()

        if msg.data == "Fin":
            self.get_logger().info("Bouton y")
            self.Fin_Urgence()

    def panel_request_callback(self, msg):
        """Même rôle que joy_callback, mais le panneau envoie directement l'état voulu."""
        requested = msg.data.strip()
        self.get_logger().info(f"Interface : demande -> {requested}")

        if requested == self.AUTONOME:
            self.Auto()
        elif requested == self.MANUEL:
            self.Joy()
        elif requested == self.SUIVEUR:
            self.Follower()
        elif requested == self.ARRET_URGENCE:
            self.Urgence()
        elif requested == self.START:
            # Bouton Start de la manette = fin d'urgence; depuis un mode actif = retour à Start
            if self.current_state == self.ARRET_URGENCE:
                self.Fin_Urgence()
            else:
                self.Fin()
        elif requested == self.STOP:
            # Stopping() appelle exit() : on ne veut pas tuer le nœud depuis un clic
            self.get_logger().warn("Interface : Stop non supporté depuis le panneau")
        else:
            self.get_logger().error(f"Interface : état inconnu '{requested}'")

    def check_system_health(self):

        # Évite de repasser sans arrêt en urgence
        if self.current_state == self.ARRET_URGENCE:
            return

        #
        # ---------- MOTEUR GAUCHE ----------
        #
        if self.left_motor_received and self.msg_l.can_id == 0:
                        self.get_logger().error(
                            f"Perte moteur gauche : L={self.msg_l.can_id}"
                        )
                        #self.Urgence()
                        return

        #
        # ---------- MOTEUR DROIT ----------
        #
        if self.right_motor_received and self.msg_r.can_id == 0:
                        self.get_logger().error(
                            f"Perte moteur droit : R={self.msg_r.can_id}"
                        )
                        #self.Urgence()
                        return

        #
        # ---------- CAMERA : plus d'images ----------
        #
        if self.camera_received:
            elapsed = (self.get_clock().now() - self.last_camera_msg_time).nanoseconds / 1e9

            if elapsed > self.camera_timeout_sec:
                self.get_logger().error(f"Timeout caméra : {elapsed:.2f}s")

                #self.Urgence()
                return

        #
        # ---------- DIAGNOSTICS ----------
        #
        if not self.camera_diagnostic_ok:
            self.get_logger().error("Diagnostic caméra en erreur")

            #self.Urgence()
            return

        #
        # ---------- LIDAR ----------
        #

        if self.lidar_received:
            elapsed = (self.get_clock().now() - self.last_lidar_msg_time).nanoseconds / 1e9

            if elapsed > self.lidar_timeout_sec:
                self.get_logger().error(f"Timeout lidar : {elapsed:.2f}s")

                #self.Urgence()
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
        if self.manuel_signal_consumed:
            return
        if self.current_state == self.START and msg.data is True:
            self.get_logger().info("Signal manuel reçu.")
            self.manuel_signal_consumed = True
            self.Joy()

    def _transition(self, to_state):
        source_id = self.current_state
        self.current_state = to_state
        self.manuel_signal_consumed = True 
        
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
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> START")

    def Auto(self):
        if self.current_state == self.START or self.current_state == self.SUIVEUR or self.current_state == self.MANUEL:
            self._transition(self.AUTONOME)
        elif self.current_state == self.AUTONOME:
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> AUTONOME")

    def Joy(self):
        if self.current_state == self.START or self.current_state == self.SUIVEUR or self.current_state == self.AUTONOME:
            self._transition(self.MANUEL)
        elif self.current_state == self.MANUEL: 
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> MANUEL")


    def Follower(self):
        if self.current_state == self.START or self.current_state == self.AUTONOME or self.current_state == self.MANUEL:
            self._transition(self.SUIVEUR)
        elif self.current_state == self.SUIVEUR:
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> SUIVEUR")


    def Fin(self):
        if self.current_state == self.AUTONOME or self.current_state == self.MANUEL or self.current_state == self.SUIVEUR:
            self._transition(self.START)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> START")


    def Urgence(self):
        if self.current_state == self.ARRET_URGENCE:
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        # Can transition to Urgence from anywhere except Stop
        #elif self.current_state == self.STOP:
        #    self.get_logger().error(f"Transition impossible: {self.current_state} -> ARRET_URGENCE")
        else:
            self._transition(self.ARRET_URGENCE)
            

    def Fin_Urgence(self):
        if self.current_state == self.ARRET_URGENCE:
            self._transition(self.START)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> START")


    def Stop(self):
        if self.current_state != self.STOP and self.current_state != self.ARRET_URGENCE:
            self._transition(self.STOP)
        elif self.current_state == self.ARRET_URGENCE:
            self.get_logger().info(f"Peux pas passer de l'état {self.current_state} à STOP directement. Fin d'urgence nécessaire.")
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> STOP")


    def on_enter_Manuel(self, event):
        self.last_mode_before_stop = self.MANUEL
        self.get_logger().info("Mode on_enter_Manuel activé")
        self._set_stop_lock(False)
        msg = Bool(); msg.data = True
        self.lock_autonome.publish(msg)

    def on_enter_Autonome(self, event):
        self.last_mode_before_stop = self.AUTONOME
        self.get_logger().info("Mode AUTONOME activé")
        self._set_stop_lock(False)
        msg = Bool()
        msg.data = False
        self.lock_autonome.publish(msg)

    def on_enter_Suiveur(self, event):
        self.last_mode_before_stop = self.SUIVEUR
        self.get_logger().info("Mode Suiveur activé")
        self._set_stop_lock(False)
        msg = Bool()
        msg.data = True
        self.lock_autonome.publish(msg)

    def on_enter_Start(self, source):
        #if source.id != "":
        #    self.get_logger().info(f"Fin {source.id} activé")
        if source.id == self.ARRET_URGENCE:
            self.get_logger().warn(f"URGENCE fini!")
            # On deactive le verrou pour bloquer le joystick
            msg = Bool()
            msg.data = False
            self.lock_emergency_stop.publish(msg)
        self._set_stop_lock(True)   
        self.get_logger().info("Mode Start activé")
        if source.id == self.STOP:
            if self.last_mode_before_stop == self.MANUEL:
                self.Joy()
            elif self.last_mode_before_stop == self.AUTONOME:
                self.Auto()
            elif self.last_mode_before_stop == self.SUIVEUR:
                self.Follower()

    def on_enter_Stop(self, event):
        self.get_logger().info("Mode Stop activé")
        self._set_stop_lock(True)


    def on_enter_Arret_Urgence(self, source):
        #if source.id == self.AUTONOME:
        #    self.get_logger().warn(f"Réinitialisation de Nav2 !")

        self.get_logger().warn(f"URGENCE depuis {source.id} !")
        # On active le verrou pour bloquer le joystick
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
