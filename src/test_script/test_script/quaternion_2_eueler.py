import rclpy  # pyright: ignore[reportMissingImports]
from rclpy.node import Node 
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Point
#from tf_transformations import euler_from_quaternion
import numpy as np


def quaternion_to_euler_angle_vectorized1(w, x, y, z):
    ysqr = y * y

    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + ysqr)
    X = np.degrees(np.arctan2(t0, t1))

    t2 = +2.0 * (w * y - z * x)
    t2 = np.where(t2>+1.0,+1.0,t2)
    #t2 = +1.0 if t2 > +1.0 else t2

    t2 = np.where(t2<-1.0, -1.0, t2)
    #t2 = -1.0 if t2 < -1.0 else t2
    Y = np.degrees(np.arcsin(t2))

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (ysqr + z * z)
    Z = np.degrees(np.arctan2(t3, t4))

    return X, Y, Z 


class quaternion_2_euler(Node):
    def __init__(self):
        super().__init__("quaternion_2_euler")

        self.euler_angle_publisher = self.create_publisher(Point, "euler_angle", 1)

        self.create_subscription(
            Imu,
            "/imu/data",
            self._on_imu,
            1
        )

        self.get_logger().info("quaternion 2 euler node started")
    
    def _on_imu(self, msg):
        (roll, pitch, yaw) = quaternion_to_euler_angle_vectorized1(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)
        out_msg = Point()
        out_msg.x = roll
        out_msg.y = pitch
        out_msg.z = yaw
        self.euler_angle_publisher.publish(out_msg)

    # Source - https://stackoverflow.com/a/56207565
# Posted by Divakar, modified by community. See post 'Timeline' for change history
# Retrieved 2026-09-28, License - CC BY-SA 4.0



def main(args=None):
    rclpy.init(args=args)
    q2e = quaternion_2_euler()
    try:
        rclpy.spin(q2e)
    except KeyboardInterrupt:
        pass
    finally:
        q2e.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
