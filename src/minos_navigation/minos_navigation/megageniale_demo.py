import math
import time
from pathlib import PurePosixPath

import rclpy
from action_msgs.msg import GoalStatus
from example_interfaces.msg import Bool as RtdeBool
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ur_dashboard_msgs.srv import GetProgramState, Load


class AllerRetourNode(Node):
    def __init__(self):
        super().__init__('aller_retour')
        self.declare_parameter('point_a', [0.140, -0.087, 2.795])
        self.declare_parameter('point_b', [3.166, -0.966, 2.745])
        self.programmes = (
            self.declare_parameter('programme_drop', 'AA_MINOS_DROP.urp').value,
            self.declare_parameter('programme_pick', 'AA_MINOS_PICK.urp').value,
        )
        self.timeout_ur = self.declare_parameter('timeout_ur', 180.0).value
        self.pause_dashboard = self.declare_parameter('pause_dashboard', 1.0).value
        state_topic = self.declare_parameter('state_topic', '/robot_state').value

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.stop_ur = self.create_client(Trigger, '/dashboard_client/stop')
        self.load_ur = self.create_client(Load, '/dashboard_client/load_program')
        self.play_ur = self.create_client(Trigger, '/dashboard_client/play')
        self.program_state_ur = self.create_client(
            GetProgramState, '/dashboard_client/program_state'
        )
        self.create_subscription(String, state_topic, self.state_cb, 10)
        self.create_subscription(
            RtdeBool,
            '/rtde/output_bit_register_64',
            self.done_cb,
            qos_profile_sensor_data,
        )

        self.active = False
        self.failed = False
        self.target = 'B'
        self.programme_idx = 0
        self.goal_pending = False
        self.goal_handle = None
        self.cancel_requested = False

        self.ur_phase = None
        self.ur_future = None
        self.ur_aborted = False
        self.rtde_done_value = None
        self.rtde_sample_at = None
        self.ur_done = False
        self.ur_deadline = 0.0
        self.ur_next_call = 0.0

        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'Prêt. Attente du mode Autonome sur {state_topic}. '
            f'Premier départ vers B, puis {self.programmes[0]}.'
        )

    def state_cb(self, msg):
        active = msg.data.strip() == 'Autonome'
        if self.failed or active == self.active:
            return
        self.active = active
        if not active:
            if self.goal_pending or self.goal_handle is not None:
                self.cancel_requested = True
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
            if self.ur_phase is not None and not self.play_requested():
                self.ur_aborted = True

    def play_requested(self):
        return self.ur_phase in ('VERIFY_PLAY', 'DONE') or (
            self.ur_phase == 'PLAY' and self.ur_future is not None
        )

    def done_cb(self, msg):
        previous = self.rtde_done_value
        self.rtde_done_value = msg.data
        self.rtde_sample_at = time.monotonic()
        if previous != msg.data and self.ur_phase is not None:
            self.get_logger().info(f'RTDE 64 = {msg.data}, étape {self.ur_phase}.')
        if msg.data and not self.failed and not self.ur_done and self.play_requested():
            self.ur_done = True
            self.get_logger().info('DONE=True reçu sur RTDE 64.')

    def tick(self):
        if self.failed:
            return
        try:
            if self.ur_phase is not None:
                self.advance_ur(time.monotonic())
            elif self.active and not self.goal_pending and self.goal_handle is None:
                if self.nav.server_is_ready():
                    self.send_goal()
                else:
                    self.get_logger().warning('Attente de Nav2.', throttle_duration_sec=5.0)
        except Exception as exc:
            self.fail(str(exc))

    def send_goal(self):
        point = self.get_parameter(f'point_{self.target.lower()}').value
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = point[0]
        pose.pose.position.y = point[1]
        pose.pose.orientation.z = math.sin(point[2] / 2.0)
        pose.pose.orientation.w = math.cos(point[2] / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.get_logger().info(f'Départ vers {self.target}.')
        self.goal_pending = True
        self.nav.send_goal_async(goal).add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        self.goal_pending = False
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.fail('But refusé par Nav2.')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.result_cb)
            if self.cancel_requested:
                handle.cancel_goal_async()
        except Exception as exc:
            self.fail(f'Erreur Nav2 : {exc}')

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

        if self.target == 'A':
            self.get_logger().info('Arrivé à A, retour vers B.')
            self.target = 'B'
            return

        now = time.monotonic()
        self.ur_phase = 'STOP'
        self.ur_aborted = False
        self.ur_done = False
        self.ur_deadline = now + self.timeout_ur
        self.ur_next_call = now
        self.get_logger().info(f'Arrivé à B, cycle UR : {self.programmes[self.programme_idx]}.')

    def advance_ur(self, now):
        if now >= self.ur_deadline:
            self.fail(f'Délai dépassé à l’étape UR {self.ur_phase}.')
            return

        if self.ur_future is not None:
            if not self.ur_future.done():
                return
            future = self.ur_future
            self.ur_future = None
            if self.ur_aborted:
                self.ur_phase = None
                return
            response = future.result()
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
            self.ur_phase = {'STOP': 'LOAD', 'LOAD': 'PLAY', 'PLAY': 'DONE'}[self.ur_phase]
            self.ur_next_call = now + self.pause_dashboard
            if self.ur_phase == 'DONE':
                self.get_logger().info('PLAY confirmé. Attente de DONE=True.')
            return

        if self.ur_aborted:
            self.ur_phase = None
            return
        if self.ur_phase == 'DONE':
            if self.ur_done:
                self.get_logger().info(
                    f'DONE reçu pour {self.programmes[self.programme_idx]}, prochaine cible A.'
                )
                self.programme_idx = 1 - self.programme_idx
                self.target = 'A'
                self.ur_phase = None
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
                self.rtde_done_value is not False
                or self.rtde_sample_at is None
                or not 0.0 <= now - self.rtde_sample_at <= 0.5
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

    def fail(self, message):
        self.failed = True
        self.active = False
        self.get_logger().error(f'{message} Démo arrêtée. Vérifie les robots avant de relancer.')


def main():
    rclpy.init()
    node = AllerRetourNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
