import math
import os
import time
from pathlib import PurePosixPath

import yaml

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from example_interfaces.msg import Bool as RtdeBool
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ur_dashboard_msgs.srv import GetProgramState, Load


# Déroulement : aller à B, lancer DROP, revenir à A, attendre, puis retourner
# à B pour PICK. Après un succès, alterner DROP/PICK ; après un échec signalé
# par le bras, refaire B -> A -> B avant de réessayer le même programme.
# Nav2 gère les déplacements ; les services Dashboard commandent le bras ;
# les registres RTDE signalent la fin et le résultat du cycle UR.

# Destinations exprimées dans le repère map : [x en m, y en m, yaw en rad].
DEFAULT_POINTS = {
    'point_a': [-3.538, 2.507, -0.756],
    'point_b': [-0.393, 0.514, 2.479],
}
DEFAULT_POINTS_FILE = os.path.expanduser(
    '~/Minos/src/minos_navigation/maps/aller_retour_points.yaml')

# Même ordre que self.programmes : DROP, PICK.
FAIL_REGISTERS = (65, 66)
# Âge maximal d’une mesure RTDE pour la considérer encore exploitable.
RTDE_MAX_AGE = 0.5
# Les bits arrivent sur des topics séparés : laisser le résultat se propager.
RTDE_RESULT_DELAY = 0.2
# Durée d’attente à A avant le prochain trajet vers B, en secondes.
PAUSE_AT_A = 3.0


# Accepter uniquement trois nombres finis : évite les buts contenant NaN,
# l’infini ou une valeur booléenne interprétable comme un entier en Python.
def valid_point(value):
    # rclpy donne les DOUBLE_ARRAY en array.array, le YAML en list
    try:
        return (len(value) == 3 and not isinstance(value, str)
                and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                        and math.isfinite(v) for v in value))
    except TypeError:
        return False


class AllerRetourNode(Node):
    def __init__(self):
        super().__init__('aller_retour')
        # Fichier où point_a / point_b sont sauvegardés à chaque modification
        # (set_point, ros2 param set) et relus au démarrage.
        # Les points dépendent de la carte : utiliser un fichier par carte (sim / réel).
        self.declare_parameter('points_file', DEFAULT_POINTS_FILE)
        self.points_file = os.path.expanduser(self.get_parameter('points_file').value)

        # Points dans le frame 'map' : [x, y, yaw]
        # Priorité : -p point_a:=... en ligne de commande > fichier > valeurs par défaut
        saved = self.load_points()
        self.declare_parameter('point_a', saved['point_a'])
        self.declare_parameter('point_b', saved['point_b'])
        self.add_on_set_parameters_callback(self.validate_points_cb)
        self.add_post_set_parameters_callback(self.save_points_cb)
        # L’indice 0 correspond à DROP / registre 65 ; l’indice 1 à PICK / 66.
        self.programmes = (
            self.declare_parameter('programme_drop', 'AA_MINOS_DROP.urp').value,
            self.declare_parameter('programme_pick', 'AA_MINOS_PICK.urp').value,
        )
        self.timeout_ur = self.declare_parameter('timeout_ur', 180.0).value
        self.pause_dashboard = self.declare_parameter('pause_dashboard', 1.0).value
        state_topic = self.declare_parameter('state_topic', '/robot_state').value

        # Une action Nav2 fournit une acceptation puis un résultat de navigation.
        # Les services Dashboard fournissent chacun une réponse à une commande.
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.stop_ur = self.create_client(Trigger, '/dashboard_client/stop')
        self.load_ur = self.create_client(Load, '/dashboard_client/load_program')
        self.play_ur = self.create_client(Trigger, '/dashboard_client/play')
        self.program_state_ur = self.create_client(
            GetProgramState, '/dashboard_client/program_state'
        )
        # Le mode du robot autorise les nouveaux départs. Les bits RTDE sont
        # lus directement ici ; ur_publisher fournit un signal séparé pour MINOS.
        self.create_subscription(String, state_topic, self.state_cb, 10)
        self.create_subscription(
            RtdeBool,
            '/rtde/output_bit_register_64',
            self.done_cb,
            qos_profile_sensor_data,
        )
        # Capturer chaque numéro dans la lambda pour associer correctement
        # les messages reçus à leur registre d’échec respectif.
        for register in FAIL_REGISTERS:
            self.create_subscription(
                RtdeBool,
                f'/rtde/output_bit_register_{register}',
                lambda msg, reg=register: self.fail_register_cb(reg, msg),
                qos_profile_sensor_data,
            )

        # État de navigation : commencer par B et ne garder qu’un seul but
        # en attente d’acceptation ou en cours d’exécution à la fois.
        self.active = False
        self.failed = False
        self.target = 'B'
        self.programme_idx = 0
        self.goal_pending = False
        self.goal_handle = None
        self.cancel_requested = False
        self.nav_resume_at = 0.0

        # État du cycle UR : None hors cycle, puis STOP -> LOAD -> PLAY -> DONE.
        # VERIFY_PLAY vérifie l’exécution si le service PLAY répond par un refus.
        # Les futures permettent d’attendre les services sans bloquer les callbacks.
        self.ur_phase = None
        self.ur_future = None
        self.ur_aborted = False
        self.rtde_done_value = None
        self.rtde_sample_at = None
        self.rtde_fail_values = {reg: None for reg in FAIL_REGISTERS}
        self.rtde_fail_sample_at = {reg: None for reg in FAIL_REGISTERS}
        self.ur_done = False
        self.ur_done_at = None
        self.ur_deadline = 0.0
        self.ur_next_call = 0.0

        # À 10 Hz, faire avancer la séquence selon les réponses et les délais,
        # pendant que les callbacks mettent à jour navigation, mode et registres.
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'Prêt. Attente du mode Autonome sur {state_topic}. '
            f'Premier départ vers B, puis {self.programmes[0]}.'
        )

    # --- Persistance des points ---
    def load_points(self):
        points = {k: list(v) for k, v in DEFAULT_POINTS.items()}
        if not os.path.exists(self.points_file):
            self.get_logger().info(
                f"{self.points_file} absent, points par défaut (créé au premier set_point)")
            return points
        try:
            with open(self.points_file) as f:
                data = yaml.safe_load(f) or {}
        except (OSError, yaml.YAMLError) as e:
            self.get_logger().error(f"Lecture de {self.points_file} impossible : {e}")
            return points
        for name in points:
            if name in data and valid_point(data[name]):
                points[name] = [float(v) for v in data[name]]
            elif name in data:
                self.get_logger().error(f"{name} invalide dans {self.points_file}, ignoré")
        self.get_logger().info(f"Points chargés depuis {self.points_file} : {points}")
        return points

    # Validation avant application : refuser une destination mal formée.
    def validate_points_cb(self, params):
        for p in params:
            if p.name in DEFAULT_POINTS and not valid_point(p.value):
                return SetParametersResult(
                    successful=False, reason=f"{p.name} doit être [x, y, yaw]")
        return SetParametersResult(successful=True)

    # Après application des paramètres, persister les deux destinations actuelles.
    # Un changement sera utilisé au prochain envoi de but, sans modifier un but en cours.
    def save_points_cb(self, params):
        if not any(p.name in DEFAULT_POINTS for p in params):
            return
        data = {name: [float(v) for v in self.get_parameter(name).value]
                for name in DEFAULT_POINTS}
        try:
            os.makedirs(os.path.dirname(self.points_file), exist_ok=True)
            tmp = self.points_file + '.tmp'
            with open(tmp, 'w') as f:
                yaml.safe_dump(data, f, default_flow_style=None)
            os.replace(tmp, self.points_file)  # atomique : jamais de fichier à moitié écrit
            self.get_logger().info(f"Points sauvegardés dans {self.points_file}")
        except OSError as e:
            self.get_logger().error(f"Sauvegarde de {self.points_file} impossible : {e}")

    # --- Réaction à la machine à états ---
    def state_cb(self, msg):
        # Seule la chaîne Autonome autorise les départs. Sortir de ce mode
        # annule la navigation, y compris si son acceptation arrive plus tard.
        active = msg.data.strip() == 'Autonome'
        if self.failed or active == self.active:
            return
        self.active = active
        if not active:
            if self.goal_pending or self.goal_handle is not None:
                self.cancel_requested = True
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
            # Abandonner la préparation du bras tant que PLAY n’a pas été envoyé.
            # Si PLAY est déjà parti, continuer à suivre le cycle jusqu’à sa fin :
            # ce callback n’envoie pas de commande STOP au programme UR en cours.
            if self.ur_phase is not None and not self.play_requested():
                self.ur_aborted = True

    # Indique si le lancement a déjà été demandé, même sans réponse du service.
    def play_requested(self):
        return self.ur_phase in ('VERIFY_PLAY', 'DONE') or (
            self.ur_phase == 'PLAY' and self.ur_future is not None
        )

    # Mémoriser la valeur et sa fraîcheur. Un True est pris en compte seulement
    # après la demande PLAY et pour un cycle encore valide.
    def done_cb(self, msg):
        previous = self.rtde_done_value
        self.rtde_done_value = msg.data
        self.rtde_sample_at = time.monotonic()
        if previous != msg.data and self.ur_phase is not None:
            self.get_logger().info(f'RTDE 64 = {msg.data}, étape {self.ur_phase}.')
        if (msg.data and not self.failed and not self.ur_aborted
                and not self.ur_done and self.play_requested()):
            self.ur_done = True
            self.ur_done_at = self.rtde_sample_at
            self.get_logger().info('DONE=True reçu sur RTDE 64.')

    # Conserver séparément le dernier résultat et son instant de réception
    # pour DROP et PICK : leurs messages n’arrivent pas avec le bit DONE.
    def fail_register_cb(self, register, msg):
        self.rtde_fail_values[register] = bool(msg.data)
        self.rtde_fail_sample_at[register] = time.monotonic()

    def finish_ur_cycle(self, now):
        # Contrat UR : écrire le résultat final (65 ou 66) AVANT DONE=1,
        # puis le conserver jusqu'au prochain cycle. DONE doit être envoyé
        # aussi en cas d'échec, une fois le cycle terminé et MINOS libre de partir.
        # Le pont RTDE doit publier ces bits en continu, même sans changement.
        if not self.ur_done or self.ur_done_at is None:
            return

        register = FAIL_REGISTERS[self.programme_idx]
        sample_at = self.rtde_fail_sample_at[register]
        failed = self.rtde_fail_values[register]
        # Attendre une mesure reçue au moins 0,2 s après DONE et encore récente,
        # pour laisser le résultat final se propager sur son propre topic.
        if (
            failed is None
            or sample_at is None
            or sample_at < self.ur_done_at + RTDE_RESULT_DELAY
            or not 0.0 <= now - sample_at <= RTDE_MAX_AGE
        ):
            self.get_logger().warning(
                f'Après DONE, attente du résultat récent sur RTDE {register}.',
                throttle_duration_sec=5.0,
            )
            return

        programme = self.programmes[self.programme_idx]
        if failed:
            # Ne pas alterner : réessayer ce programme après B -> A -> B.
            self.get_logger().warning(
                f'ÉCHEC de {programme} (RTDE {register}=1). '
                f'Trajet B -> A -> B, puis nouvelle tentative de {programme}.'
            )
        else:
            self.programme_idx = 1 - self.programme_idx
            self.get_logger().info(
                f'SUCCÈS de {programme} (RTDE {register}=0). '
                f'Trajet B -> A -> B, puis {self.programmes[self.programme_idx]}.'
            )
        self.target = 'A'
        self.ur_phase = None

    # --- Gestion des buts Nav2 ---
    def make_pose(self, p):
        # Construire un but daté dans map ; pour un robot plan, seul le yaw
        # est nécessaire et son quaternion n’a que les composantes z et w.
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = p[0]
        pose.pose.position.y = p[1]
        pose.pose.orientation.z = math.sin(p[2] / 2.0)
        pose.pose.orientation.w = math.cos(p[2] / 2.0)
        return pose

    # Première réponse de l’action : Nav2 accepte ou refuse le but.
    # Le résultat final sera reçu séparément dans result_cb.
    def goal_response_cb(self, future):
        self.goal_pending = False
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.fail('But refusé par Nav2.')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.result_cb)
            # Le mode peut avoir changé pendant l’attente d’acceptation du but.
            if self.cancel_requested:
                handle.cancel_goal_async()
        except Exception as exc:
            self.fail(f'Erreur Nav2 : {exc}')

    # À la fin du déplacement, ne poursuivre la démo que sur un succès Nav2
    # et si aucun changement de mode ou arrêt logiciel ne l’a interrompue.
    def result_cb(self, future):
        self.goal_handle = None
        interrupted = self.cancel_requested
        self.cancel_requested = False
        if interrupted or not self.active or self.failed:
            return

        try:
            status = future.result().status
        except Exception as exc:
            self.fail(f'Résultat Nav2 indisponible : {exc}')
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.fail(f'Navigation terminée avec le statut {status}.')
            return

        # À A, préparer le retour vers B après une pause non bloquante.
        if self.target == 'A':
            self.nav_resume_at = time.monotonic() + PAUSE_AT_A
            self.get_logger().info(
                f'Arrivé à A, attente de {PAUSE_AT_A:g} secondes avant le retour vers B.'
            )
            self.target = 'B'
            return

        now = time.monotonic()
        # À B, initialiser un nouveau cycle UR avec un délai global maximal.
        self.ur_phase = 'STOP'
        self.ur_aborted = False
        self.ur_done = False
        self.ur_done_at = None
        self.ur_deadline = now + self.timeout_ur
        self.ur_next_call = now
        self.get_logger().info(f'Arrivé à B, cycle UR : {self.programmes[self.programme_idx]}.')

    # Une étape est traitée à chaque passage du timer : attendre une réponse,
    # choisir l’étape suivante, puis envoyer sa requête quand le délai le permet.
    # Les délais UR utilisent une horloge monotone, indépendante de l’heure ROS.
    def advance_ur(self, now):
        if now >= self.ur_deadline:
            self.fail(f'Délai dépassé à l’étape UR {self.ur_phase}.')
            return
        # Une seule requête Dashboard à la fois ; revenir au timer tant que
        # sa réponse n’est pas disponible pour continuer à recevoir les messages.

        if self.ur_future is not None:
            if not self.ur_future.done():
                return
            future = self.ur_future
            self.ur_future = None
            if self.ur_aborted:
                self.ur_phase = None
                return
            try:
                response = future.result()
            except Exception as exc:
                self.fail(f'Erreur Dashboard à l’étape {self.ur_phase} : {exc}')
                return
            if response is None:
                self.fail(f'Réponse Dashboard vide à l’étape {self.ur_phase}.')
                return
            # Après un refus PLAY, vérifier le nom du programme et son état :
            # le contrôleur peut déjà être en train d’exécuter le programme attendu.
            if self.ur_phase == 'VERIFY_PLAY':
                expected = PurePosixPath(self.programmes[self.programme_idx]).name
                if (
                    response.success
                    and response.state.state.strip().upper() == 'PLAYING'
                    and PurePosixPath(response.program_name.strip()).name == expected
                ):
                    self.ur_phase = 'DONE'
                    self.get_logger().info(
                        f'{expected} confirmé PLAYING. Attente de DONE=True.'
                    )
                else:
                    self.fail(f'Exécution de {expected} non confirmée : {response}')
                return

            if not response.success:
                if self.ur_phase == 'PLAY':
                    self.ur_phase = 'VERIFY_PLAY'
                    self.get_logger().warning(
                        f'PLAY refusé : {response}. Vérification du programme en cours.'
                    )
                else:
                    self.fail(f'UR {self.ur_phase} refusé : {response}')
                return
            # Respecter l’ordre arrêt / chargement / démarrage et espacer les
            # commandes pour laisser au contrôleur le temps de les traiter.
            self.ur_phase = {'STOP': 'LOAD', 'LOAD': 'PLAY', 'PLAY': 'DONE'}[self.ur_phase]
            self.ur_next_call = now + self.pause_dashboard
            if self.ur_phase == 'DONE':
                self.get_logger().info('PLAY confirmé. Attente de DONE=True.')
            return

        if self.ur_aborted:
            self.ur_phase = None
            return
        # DONE désigne ici l’étape d’attente du signal de fin, pas une fin acquise.
        if self.ur_phase == 'DONE':
            self.finish_ur_cycle(now)
            return
        if self.ur_phase == 'VERIFY_PLAY':
            if self.program_state_ur.service_is_ready():
                self.ur_future = self.program_state_ur.call_async(GetProgramState.Request())
            else:
                self.get_logger().warning(
                    'Attente du service Dashboard program_state.',
                    throttle_duration_sec=5.0,
                )
            return
        if not self.active or now < self.ur_next_call:
            return

        if self.ur_phase == 'STOP':
            client, request = self.stop_ur, Trigger.Request()
        elif self.ur_phase == 'LOAD':
            client = self.load_ur
            request = Load.Request(filename=self.programmes[self.programme_idx])
        else:
            if (
                # Exiger un DONE=False récent avant PLAY évite de prendre
                # un True conservé du cycle précédent pour une nouvelle fin.
                self.rtde_done_value is not False
                or self.rtde_sample_at is None
                or not 0.0 <= now - self.rtde_sample_at <= RTDE_MAX_AGE
            ):
                self.get_logger().warning(
                    'Avant PLAY, attente du registre 64 au repos (False récent).',
                    throttle_duration_sec=5.0,
                )
                return
            client, request = self.play_ur, Trigger.Request()

        if client.service_is_ready():
            self.ur_future = client.call_async(request)
        else:
            self.get_logger().warning(
                f'Attente du service Dashboard pour {self.ur_phase}.',
                throttle_duration_sec=5.0,
            )

    # --- Boucle principale : navigation A/B et séquence UR ---
    def tick(self):
        if self.failed:
            return
        now = time.monotonic()
        if self.ur_phase is not None:
            # Si PLAY a déjà été demandé, suivre sa fin même si le mode change.
            # Aucun nouveau déplacement ne part tant que le mode est inactif.
            self.advance_ur(now)
            return
        if not self.active or self.goal_pending or self.goal_handle is not None:
            return
        # Attente non bloquante : les callbacks ROS restent disponibles.
        if now < self.nav_resume_at:
            return
        if not self.nav.server_is_ready():
            self.get_logger().warning(
                'Attente du serveur Nav2 navigate_to_pose.',
                throttle_duration_sec=5.0,
            )
            return

        # Lire la destination au moment du départ pour utiliser les derniers
        # points définis par set_point ou par les paramètres ROS.
        point = self.get_parameter(f'point_{self.target.lower()}').value
        if not valid_point(point):
            self.fail(f'Point {self.target} invalide : {point}.')
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(point)
        self.goal_pending = True
        self.cancel_requested = False
        self.get_logger().info(f'Départ vers {self.target}.')
        try:
            future = self.nav.send_goal_async(goal)
            future.add_done_callback(self.goal_response_cb)
        except Exception as exc:
            self.goal_pending = False
            self.fail(f'Envoi du but Nav2 impossible : {exc}')

    # Verrouiller la démo après une erreur : un changement de mode ne la relance
    # pas. Cette fonction ne commande pas directement l’arrêt du bras ni de Nav2.
    def fail(self, message):
        self.failed = True
        self.active = False
        self.get_logger().error(f'{message} Démo arrêtée. Vérifie les robots avant de relancer.')


def main():
    rclpy.init()
    node = AllerRetourNode()
    try:
        # L’exécuteur distribue les messages, réponses de services et événements
        # du timer ; aucune boucle d’attente bloquante ne pilote la séquence.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
