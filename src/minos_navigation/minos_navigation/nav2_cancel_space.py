#!/usr/bin/env python3
"""Annuler la navigation Nav2 avec ESPACE (Ubuntu / ROS 2 Jazzy).

Lancer dans un terminal avec ROS 2 source et Nav2 deja lance :
    python3 nav2_cancel_space.py

Le terminal doit avoir le focus. ESPACE annule, Q ou Ctrl+C quitte.
Compatible avec les goals envoyes depuis RViz ou un autre programme.
Pour un robot avec namespace :
    python3 nav2_cancel_space.py --ros-args -r __ns:=/minos

Il s'agit d'une demande d'annulation Nav2, pas d'un arret d'urgence materiel.
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from action_msgs.srv import CancelGoal
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class CancelOnSpace(Node):
    def __init__(self):
        super().__init__("nav2_cancel_space")

        # Noms relatifs : respectent un eventuel namespace ROS.
        # Annuler aussi la mission de waypoints evite qu'elle envoie le
        # prochain goal apres l'annulation du goal courant.
        actions = ("follow_waypoints", "navigate_through_poses", "navigate_to_pose")
        self._cancel_clients = {
            action: self.create_client(CancelGoal, f"{action}/_action/cancel_goal")
            for action in actions
        }
        self._pending_cancels = {}
        self.create_timer(0.1, self.check_responses)

    def cancel_navigation(self):
        sent = 0
        for action, client in self._cancel_clients.items():
            if action in self._pending_cancels or not client.service_is_ready():
                continue

            # UUID nul + timestamp nul = tous les goals de CE serveur.
            # Aucun goal handle RViz n'est necessaire.
            request = CancelGoal.Request()
            future = client.call_async(request)
            self._pending_cancels[action] = (future, time.monotonic())
            sent += 1

        if sent:
            self.get_logger().info("ESPACE : demande d'annulation envoyee.")
        elif self._pending_cancels:
            self.get_logger().info("Annulation deja demandee, reponse en attente.")
        else:
            self.get_logger().warning(
                "Aucun service Nav2 disponible. Verifie Nav2, le namespace "
                "et ROS_DOMAIN_ID, puis appuie a nouveau sur ESPACE."
            )

    def check_responses(self):
        for action, (future, started) in list(self._pending_cancels.items()):
            if future.done():
                del self._pending_cancels[action]
                try:
                    response = future.result()
                    if response.return_code != CancelGoal.Response.ERROR_NONE:
                        self.get_logger().warning(
                            f"{action} : annulation refusee "
                            f"(code {response.return_code})."
                        )
                    elif response.goals_canceling:
                        self.get_logger().info(
                            f"{action} : annulation acceptee pour "
                            f"{len(response.goals_canceling)} goal(s), en cours."
                        )
                    else:
                        self.get_logger().info(f"{action} : aucun goal a annuler.")
                except Exception as exc:
                    self.get_logger().error(f"{action} : {exc}")
            elif time.monotonic() - started > 5.0:
                del self._pending_cancels[action]
                future.cancel()
                self.get_logger().warning(
                    f"{action} : aucune reponse apres 5 s; annulation non confirmee."
                )


def main():
    if not sys.stdin.isatty():
        print("Lance ce script directement dans un terminal interactif.", file=sys.stderr)
        return 1

    fd = sys.stdin.fileno()
    original_settings = termios.tcgetattr(fd)
    rclpy.init()
    node = CancelOnSpace()

    try:
        # Lecture immediate, sans Entree. Ctrl+C reste operationnel.
        tty.setcbreak(fd)
        print("\nESPACE : annuler la navigation | Q / Ctrl+C : quitter")
        print("Garde ce terminal selectionne.\n", flush=True)
        last_press = -float("inf")

        while rclpy.ok():
            # Traiter les reponses ROS sans bloquer la lecture du clavier.
            rclpy.spin_once(node, timeout_sec=0.02)
            if not select.select([fd], [], [], 0.02)[0]:
                continue

            key = os.read(fd, 1)
            if not key or key in (b"q", b"Q", b"\x03", b"\x04"):
                break
            if key == b" " and time.monotonic() - last_press >= 0.3:
                last_press = time.monotonic()
                node.cancel_navigation()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Toujours restaurer l'affichage et la saisie normaux du terminal.
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, original_settings)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        print("\nScript ferme.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
