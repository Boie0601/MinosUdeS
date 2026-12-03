#!/usr/bin/env python3
"""Transmet les changements du bit DONE de l'UR à MINOS."""

import rclpy
from example_interfaces.msg import Bool as RtdeBool
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool


class UrDonePublisher(Node):
    def __init__(self):
        super().__init__('ur_done_publisher')
        self.previous_done = None

        self.done_publisher = self.create_publisher(
            Bool, '/minos/bras_ur_done', 10
        )
        self.done_subscription = self.create_subscription(
            RtdeBool,
            '/rtde/output_bit_register_64',
            self.on_rtde_done,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            'Écoute du registre DONE 64 sur /rtde/output_bit_register_64.'
        )

    def on_rtde_done(self, msg):
        done = msg.data
        previous_done = self.previous_done
        self.previous_done = done

        if done == previous_done:
            return

        # Un registre déjà à True au démarrage peut dater du cycle précédent.
        if done and previous_done is None:
            return

        self.done_publisher.publish(Bool(data=done))
        if done:
            self.get_logger().info('DONE=True publié sur /minos/bras_ur_done.')


def main():
    rclpy.init()
    node = UrDonePublisher()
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
