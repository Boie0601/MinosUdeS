import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped, Twist
from sensor_msgs.msg import Joy
from minos_interfaces.msg import MotorState
from rclpy.qos import QoSProfile, DurabilityPolicy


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
        self.lock_emergency_stop = self.create_publisher(Bool, '/emergency_stop', 10)
        self.lock_autonome = self.create_publisher(Bool, '/block_autonome', 10)
        
        #Pour publier l'état de la machine à été a un fréquence voulu
        self.timer = self.create_timer(1.0, self.publish_current_state)

        # Pour ne pas répéter le même bouton de manette plusieurs fois
        self.last_buttons_state = [0] * 20 

        self.subscription_emergency = self.create_subscription(
            Bool,
            'emergency_stop',
            self.emergency_callback,
            10)
        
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
        
        self.subscription_joy = self.create_subscription(
            String,
            '/key_state',
            self.key_state_callback,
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
        if msg.data == True:
            self.Urgence()
            print(f"robot state{msg.data}")
        else:
            if self.current_state == self.ARRET_URGENCE:
                self.Fin_Urgence()    
                print(f"robot state{msg.data}")

    def twist_callback(self, msg):
        if self.current_state == self.ARRET_URGENCE:
            self.get_logger().error(
                f" Commande de vitesse non envoyé, état d'urgence active")
            
        else:
            lin_x = msg.linear.x
            ang_z = msg.angular.z

            new_msg = Twist()
            new_msg.linear.x = lin_x
            new_msg.angular.z = ang_z
            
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


    def publish_current_state(self):
        msg = String()
        msg.data = self.current_state
        self.publisher_.publish(msg)
    
    def manuel_active_callback(self, msg):
        if self.current_state == self.START:
            if msg.data is True:
                self.get_logger().info("Signal manuel reçu.")
                self.Joy()

    def _transition(self, to_state):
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
        elif self.current_state != self.STOP:
            self._transition(self.ARRET_URGENCE)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> ARRET_URGENCE")
            

    def Fin_Urgence(self):
        if self.current_state == self.ARRET_URGENCE:
            self._transition(self.START)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> START")
            

    def Stopping(self):
        if self.current_state != self.STOP:
            #self._transition(self.STOP)
            exit()
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> STOP")
            

    def on_enter_Manuel(self, event):
        self.get_logger().info("Mode on_enter_Manuel activé")
        msg = Bool()
        msg.data = True
        self.lock_autonome.publish(msg)

    def on_enter_Autonome(self, event):
        self.get_logger().info("Mode AUTONOME activé")
        msg = Bool()
        msg.data = False
        self.lock_autonome.publish(msg)

    def on_enter_Suiveur(self, event):
        self.get_logger().info("Mode Suiveur activé")
        msg = Bool()
        msg.data = True
        self.lock_autonome.publish(msg)

    def on_enter_Start(self, source):
        #if source.id != "":
        #    self.get_logger().info(f"Fin {source.id} activé")
        if source.id == self.ARRET_URGENCE:
            self.get_logger().warn(f"URGENCE fini!")
            # On active le verrou pour bloquer le joystick
            msg = Bool()
            msg.data = False
            self.lock_emergency_stop.publish(msg)
        self.get_logger().info("Mode Start activé")

    def on_enter_Stop(self, event):
        self.get_logger().info("Mode Stop activé")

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