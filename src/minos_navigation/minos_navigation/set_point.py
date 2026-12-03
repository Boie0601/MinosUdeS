"""Enregistre la pose actuelle du robot comme point_a ou point_b de /aller_retour.

Usage :
    ros2 run minos_navigation set_point a    -> point_a = pose actuelle
    ros2 run minos_navigation set_point b    -> point_b = pose actuelle

Lit la TF map -> base_footprint (comme tf2_echo) puis appelle le service
/aller_retour/set_parameters (comme ros2 param set).
"""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from rcl_interfaces.srv import SetParameters
from tf2_ros import Buffer, TransformListener, TransformException


class SetPointNode(Node):
    def __init__(self):
        super().__init__('set_point')
        self.declare_parameter('target_node', '/aller_retour')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('timeout', 5.0)  # secondes

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        target = self.get_parameter('target_node').value
        self.param_client = self.create_client(SetParameters, f'{target}/set_parameters')

    def get_pose(self):
        """Retourne [x, y, yaw] du robot dans le frame map, ou None."""
        map_frame = self.get_parameter('map_frame').value
        robot_frame = self.get_parameter('robot_frame').value
        timeout = self.get_parameter('timeout').value

        deadline = self.get_clock().now().nanoseconds + timeout * 1e9
        while rclpy.ok() and self.get_clock().now().nanoseconds < deadline:
            try:
                tf = self.tf_buffer.lookup_transform(map_frame, robot_frame, Time())
                break
            except TransformException:
                rclpy.spin_once(self, timeout_sec=0.1)
        else:
            self.get_logger().error(
                f"Aucune TF {map_frame} -> {robot_frame} reçue en {timeout}s "
                "(localisation active ?)")
            return None

        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return [round(t.x, 3), round(t.y, 3), round(yaw, 3)]

    def set_point(self, name, value):
        """Appelle <target_node>/set_parameters. Retourne True si accepté."""
        target = self.get_parameter('target_node').value
        if not self.param_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(f"Noeud {target} introuvable (est-il lancé ?)")
            return False

        req = SetParameters.Request()
        req.parameters = [
            Parameter(name, Parameter.Type.DOUBLE_ARRAY, value).to_parameter_msg()]
        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        if future.result() is None:
            self.get_logger().error("Pas de réponse au set_parameters")
            return False
        result = future.result().results[0]
        if not result.successful:
            self.get_logger().error(f"Paramètre refusé : {result.reason}")
            return False
        self.get_logger().info(f"{target} {name} = {value}")
        return True


def main():
    rclpy.init()
    args = remove_ros_args(sys.argv)[1:]
    if len(args) != 1 or args[0].lower() not in ('a', 'b'):
        print("Usage: ros2 run minos_navigation set_point a|b", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)
    name = f'point_{args[0].lower()}'

    node = SetPointNode()
    ok = False
    try:
        pose = node.get_pose()
        if pose is not None:
            node.get_logger().info(
                f"Pose actuelle : x={pose[0]}  y={pose[1]}  yaw={pose[2]} rad")
            ok = node.set_point(name, pose)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
