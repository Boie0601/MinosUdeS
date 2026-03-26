import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped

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
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, 'cmd_vel_state_mach', 10)
        
        # Timer pour publier l'état toutes les secondes
        self.timer = self.create_timer(1.0, self.publish_current_state)

        self.subscription_cmd = self.create_subscription(
            String,
            'robot_command',
            self.listener_callback,
            10)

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
            TwistStamped,
            '/cmd_vel',
            self.twist_callback,
            10)
        
        self.get_logger().info("Machine d'État en attente de commandes sur /robot_command...")
        self.get_logger().info("Machine d'État en attente de commandes sur /emergency_stop...")

    def listener_callback(self, msg):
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
            self.get_logger().warn(f"Commande inconnue : {command}")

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
            # 1. Extraction des données
            lin_x = msg.twist.linear.x
            ang_z = msg.twist.angular.z

            # 3. RENVOI (PUBLISH) sur le nouveau topic
            # On peut renvoyer le même message ou en créer un nouveau
            new_msg = TwistStamped()
            new_msg.header.stamp = self.get_clock().now().to_msg()
            new_msg.header.frame_id = "base_link"
            new_msg.twist.linear.x = lin_x
            new_msg.twist.angular.z = ang_z
            
            self.cmd_vel_publisher.publish(new_msg)
            self.get_logger().info(
                f" Envoi -> Lin: {new_msg.twist.linear.x:.2f} m/s | Ang: {new_msg.twist.angular.z:.2f} rad/s")


    def publish_current_state(self):
        msg = String()
        msg.data = self.current_state
        self.publisher_.publish(msg)
    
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
        if self.current_state == self.START:
            self._transition(self.AUTONOME)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> AUTONOME")

    def Joy(self):
        if self.current_state == self.START:
            self._transition(self.ATTENTE_COMMANDE)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> ATTENTE_COMMANDE")
            exit()

    def Follower(self):
        if self.current_state == self.START:
            self._transition(self.SUIVEUR)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> SUIVEUR")
            exit()

    def Joy_Auto(self):
        if self.current_state == self.ATTENTE_COMMANDE:
            self._transition(self.AUTONOME)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> AUTONOME")
            exit()

    def Joy_Man(self):
        if self.current_state == self.ATTENTE_COMMANDE:
            self._transition(self.MANUEL)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> MANUEL")
            exit()

    def Joy_Follower(self):
        if self.current_state == self.ATTENTE_COMMANDE:
            self._transition(self.SUIVEUR)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> SUIVEUR")
            exit()

    def Fin(self):
        if self.current_state == self.AUTONOME or self.current_state == self.MANUEL or self.current_state == self.SUIVEUR:
            self._transition(self.START)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> START")
            exit()

    def Urgence(self):
        # Can transition to Urgence from anywhere except Stop
        if self.current_state != self.STOP:
            self._transition(self.ARRET_URGENCE)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> ARRET_URGENCE")
            exit()

    def Fin_Urgence(self):
        if self.current_state == self.ARRET_URGENCE:
            self._transition(self.START)
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> START")
            exit()

    def Stopping(self):
        if self.current_state != self.STOP:
            #self._transition(self.STOP)
            exit()
        else:
            self.get_logger().error(f"Transition impossible: {self.current_state} -> STOP")
            exit()

    # --- Callbacks (Logique) ---
    def on_enter_Attente_Commande(self, event):
        self.get_logger().info("Mode Attente_Commande( activé")

    def on_enter_Manuel(self, event):
        self.get_logger().info("Mode on_enter_Manuel activé")

    def on_enter_Autonome(self, event):
        self.get_logger().info("Mode AUTONOME activé")

    def on_enter_Suiveur(self, event):
        self.get_logger().info("Mode Suiveur activé")

    def on_enter_Start(self, source):
        if source.id != "":
            self.get_logger().info(f"Fin {source.id} activé")
        self.get_logger().info("Mode Start activé")

    def on_enter_Stop(self, event):
        self.get_logger().info("Mode Stop activé")

    def on_enter_Arret_Urgence(self, source):
        if source.id == self.AUTONOME:
            self.get_logger().warn(f"Réinitialisation de Nav2 !")
        self.get_logger().warn(f"URGENCE depuis {source.id} !")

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