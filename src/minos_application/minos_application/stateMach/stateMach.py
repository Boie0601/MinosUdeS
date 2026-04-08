import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped, Twist
from sensor_msgs.msg import Joy
from minos_interfaces.msg import MotorState


class RobotStateMachine(Node): # Hérite de Node
    # Constantes d'état
    START = "Start"
    ARRET_URGENCE = "Arret_Urgence"
    ATTENTE_COMMANDE = "Attente_Commande"
    AUTONOME = "Autonome"
    MANUEL = "Manuel"
    SUIVEUR = "Suiveur"
    STOP = "Stop"

    def __init__(self):
        super().__init__('robot_state_machine') # Initialise le nœud ROS 2
        self.current_state = self.START
        
        # Publisher pour informer les autres nœuds de l'état actuel
        self.publisher_ = self.create_publisher(String, 'robot_state', 10)
        # Nouveau publisher pour renvoyer la vitesse traitée
        #self.cmd_vel_publisher = self.create_publisher(TwistStamped, 'cmd_vel_state_mach', 10)
        self.cmd_vel_publisher = self.create_publisher(Twist, 'cmd_vel_state_mach', 10)

        self.lock_emergency_stop = self.create_publisher(Bool, '/emergency_stop', 10)

        self.lock_autonome = self.create_publisher(Bool, '/block_autonome', 10)

        """self.pub_left_motor = self.create_publisher(MotorState, 'motor_left_state', 10)

        self.pub_right_motor = self.create_publisher(MotorState, 'motor_right_state', 10)"""
        
        # Timer pour publier l'état toutes les secondes
        self.timer = self.create_timer(1.0, self.publish_current_state)

        # Stocke l'état des boutons du message précédent (ex: 10 boutons par défaut)
        self.last_buttons_state = [0] * 20 

        """self.subscription_cmd = self.create_subscription(
            String,
            'robot_command',
            self.listener_callback,
            10)"""

        # Nouvel abonnement pour l'urgence venant du PLC
        self.subscription_emergency = self.create_subscription(
            Bool,
            'emergency_stop',
            self.emergency_callback,
            10)
        
        # Nouvel abonnement pour l'urgence venant du PLC
        """self.subscription_twist = self.create_subscription(
            TwistStamped,
            'cmd_vel_fb',
            self.twist_callback,
            10)"""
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
        
        """self.sub_left_wheel = self.create_subscription(
            MotorState,
            'motor_left_state_mach',
            self.left_motor_state_callback,
            10
        )

        self.sub_right_wheel = self.create_subscription(
            MotorState,
            'motor_right_state_mach',
            self.right_motor_state_callback,
            10
        )"""
        
        self.get_logger().info("Machine d'État en attente de commandes sur /robot_command...")
        self.get_logger().info("Machine d'État en attente de commandes sur /emergency_stop...")

    """def listener_callback(self, msg):
        command = msg.data.lower()
        self.get_logger().info(f"Commande reçue : {command}")

        # Logique pour mapper les messages reçus à tes fonctions
        if command == "auto":
            self.Auto()
        elif command == "joy":
            self.Joy()
        elif command == "follower":
            self.Follower()
        elif command == "joy_auto":
            self.Joy_Auto()
        elif command == "joy_man":
            self.Joy_Man()
        elif command == "joy_follower":
            self.Joy_Follower()
        elif command == "fin":
            self.Fin()
        elif command == "urgence":
            self.Urgence()
        elif command == "fin_urgence":
            self.Fin_Urgence()
        elif command == "stopping":
            self.Stopping()
        else:
            self.get_logger().warn(f"Commande inconnue : {command}")"""

    def emergency_callback(self, msg):
        if msg.data == True:
            self.Urgence()
            print(f"robot state{msg.data}")
        else:
            if self.current_state == self.ARRET_URGENCE:
                self.Fin_Urgence()    
                print(f"robot state{msg.data}")

    def twist_callback(self, msg):
        self.get_logger().error(
                f" Entre")
        if self.current_state == self.ARRET_URGENCE:
            self.get_logger().error(
                f" Commande de vitesse non envoyé, état d'urgence active")
            
        else:
            # 1. Extraction directe (Twist n'a pas de champ .twist)
            lin_x = msg.linear.x
            ang_z = msg.angular.z

            # 3. RENVOI (PUBLISH) sur le nouveau topic
            # On peut renvoyer le même message ou en créer un nouveau
            #new_msg = TwistStamped()
            new_msg = Twist()
            #new_msg.header.stamp = self.get_clock().now().to_msg()
            #new_msg.header.frame_id = "base_link"
            new_msg.linear.x = lin_x
            new_msg.angular.z = ang_z
            
            self.cmd_vel_publisher.publish(new_msg)
            self.get_logger().info(
                f" Envoi -> Lin: {new_msg.linear.x:.2f} m/s | Ang: {new_msg.angular.z:.2f} rad/s")
            
    def joy_callback(self, msg):
        # On s'assure que la liste est assez grande pour éviter les erreurs d'index
        if len(self.last_buttons_state) < len(msg.buttons):
            self.last_buttons_state = [0] * len(msg.buttons)

        # Détection du Bouton A (Index 0)
        if msg.buttons[0] == 1 and self.last_buttons_state[0] == 0:
            self.get_logger().info("Bouton A pressé (Front montant) !")
            self.Auto()

        # Détection du Bouton B (Index 1)
        if msg.buttons[1] == 1 and self.last_buttons_state[1] == 0:
            self.get_logger().info("Bouton B pressé (Front montant) !")
            self.Joy()

        # Détection du Bouton X (Index 2)
        if msg.buttons[2] == 1 and self.last_buttons_state[2] == 0:
            self.get_logger().info("Bouton X pressé (Front montant) !")
            self.Follower()

        # Détection du Bouton X (Index 2)
        if msg.buttons[8] == 1 and self.last_buttons_state[8] == 0:
            self.get_logger().info("Bouton Xbox pressé (Front montant) !")
            self.Urgence()

        # Détection du Bouton X (Index 2)
        if msg.buttons[7] == 1 and self.last_buttons_state[7] == 0:
            self.get_logger().info("Bouton LB pressé (Front montant) !")
            self.Fin_Urgence()

        # TRÈS IMPORTANT : Mettre à jour l'état précédent pour le prochain message
        self.last_buttons_state = list(msg.buttons)


    def publish_current_state(self):
        msg = String()
        msg.data = self.current_state
        self.publisher_.publish(msg)

    """def left_motor_state_callback(self, msg: MotorState):
        if self.current_state == self.AUTONOME:
            self.pub_left_motor.publish(msg)
            self.get_logger().info(
                f"Moteur GAUCHE - ID: {msg.can_id} | RPM: {msg.spd_erpm:.2f} | Temp: {msg.temp_c}°C")

    def right_motor_state_callback(self, msg: MotorState):
        if self.current_state == self.AUTONOME:
            self.pub_right_motor.publish(msg)
            self.get_logger().info(
                f"Moteur DROIT  - ID: {msg.can_id} | RPM: {msg.spd_erpm:.2f} | Temp: {msg.temp_c}°C")"""
    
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
            self.get_logger().error(f"Transition impossible: {self.current_state} -> ATTENTE_COMMANDE")
            

    def Follower(self):
        if self.current_state == self.START or self.current_state == self.AUTONOME or self.current_state == self.MANUEL:
            self._transition(self.SUIVEUR)
        elif self.current_state == self.SUIVEUR: 
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> SUIVEUR")
            

    def Joy_Auto(self):
        if self.current_state == self.ATTENTE_COMMANDE or self.current_state == self.SUIVEUR or self.current_state == self.MANUEL:
            self._transition(self.AUTONOME)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> AUTONOME")
            

    def Joy_Man(self):
        if self.current_state == self.ATTENTE_COMMANDE or self.current_state == self.SUIVEUR or self.current_state == self.AUTONOME:
            self._transition(self.MANUEL)
        elif self.current_state == self.MANUEL: 
            self.get_logger().info(f"Déjà à l'état {self.current_state}")
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> MANUEL")
            

    def Joy_Follower(self):
        if self.current_state == self.ATTENTE_COMMANDE or self.current_state == self.AUTONOME or self.current_state == self.MANUEL:
            self._transition(self.SUIVEUR)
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
            

    # --- Callbacks (Logique) ---
    def on_enter_Attente_Commande(self, event):
        self.get_logger().info("Mode Attente_Commande( activé")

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