
import rclpy
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import AccelWithCovarianceStamped
from sensor_msgs.msg import Imu
#from tf_transformations import euler_from_quaternion
#from quaternion_2_eueler import quaternion_to_euler_angle_vectorized1
from .ekf_valid import valid_test
from std_srvs.srv import Empty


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

class ekf_residue_tester(Node):
    def __init__(self):
        super().__init__("ekf_residue_tester")
        self.get_logger().info("EKF tester node started ")

        self.declare_parameter("read_topics", False)
        self.observable_state = ["x", "y", "yaw", "vx", "vy", "d_yaw", "ax", "ay"]
        self.declare_parameter("stats_var", 'x')
        self.innovation = {state: [] for state in self.observable_state}
        self.valid_ekf = {k: valid_test(k) for k in self.observable_state}

        self.last_odom_out = Odometry()
        self.last_odom_in = Odometry()
        self.last_accel_out = AccelWithCovarianceStamped()
        self.last_accel_in = AccelWithCovarianceStamped()
        self.last_orientation_in = Odometry()

        self.create_subscription(Odometry, '/odometry/filtered', self._on_robot_odom, 1)
        self.create_subscription(AccelWithCovarianceStamped, '/accel/filtered', self._on_robot_accel, 1)
        self.create_subscription(Imu, '/imu/data', self._on_imu, 1)
        self.create_subscription(Odometry, '/odom', self._on_wheel_odom, 1)

        self.srv = self.create_service(Empty, 'get_stats', self.get_stats)
        
    def _on_robot_odom(self, odom):
        if self.get_parameter('read_topics').value:
            self.last_odom_out = odom
            self.get_innovation()

    def _on_robot_accel(self, accel):
        if self.get_parameter('read_topics').value:
            self.last_accel_out = accel
            self.get_innovation()
    
    def _on_imu(self, msg):
        if self.get_parameter('read_topics').value:
            self.last_accel_in.header = msg.header
            self.last_accel_in.accel.accel.linear = msg.linear_acceleration
            self.last_orientation_in.header = msg.header
            self.last_orientation_in.pose.pose.orientation = msg.orientation
            self.last_orientation_in.twist.twist.angular = msg.angular_velocity
            self.get_innovation()

    def _on_wheel_odom(self, msg):
        if self.get_parameter('read_topics').value:
            self.last_odom_in = msg
            self.get_innovation()

    def get_innovation(self):
        if self.last_orientation_in is not None and self.last_odom_out is not None:
            time_in = self.last_orientation_in.header.stamp.sec + self.last_orientation_in.header.stamp.nanosec * 1e-9
            time_out = self.last_odom_out.header.stamp.sec + self.last_odom_out.header.stamp.nanosec * 1e-9
            # self.get_logger().info(f'time in {time_in}')
            # self.get_logger().info(f'time out {time_out}')
            # self.get_logger().info(f'delta {abs(time_in - time_out)}')

            if abs(time_in - time_out) < 1e-2:  # tolerance of 1 ms
                orientation_in = self.last_orientation_in.pose.pose.orientation
                yaw_in = quaternion_to_euler_angle_vectorized1(orientation_in.w, orientation_in.x, orientation_in.y, orientation_in.z)[-1]
                orientation_out = self.last_odom_out.pose.pose.orientation
                yaw_out = quaternion_to_euler_angle_vectorized1(orientation_out.w, orientation_out.x, orientation_out.y, orientation_out.z)[-1]
                self.innovation['yaw'].append(yaw_out - yaw_in)
                self.innovation['d_yaw'].append(self.last_odom_out.twist.twist.angular.z - self.last_orientation_in.twist.twist.angular.z)
                

        if self.last_odom_in is not None and self.last_odom_out is not None:
            if abs((self.last_odom_in.header.stamp.sec + self.last_odom_in.header.stamp.nanosec * 1e-9) -
            (self.last_odom_out.header.stamp.sec + self.last_odom_out.header.stamp.nanosec * 1e-9)) < 1e-2:  # tolerance of 1 ms
                self.innovation['x'].append(self.last_odom_out.pose.pose.position.x - self.last_odom_in.pose.pose.position.x)
                self.innovation['y'].append(self.last_odom_out.pose.pose.position.y - self.last_odom_in.pose.pose.position.y)
                self.innovation['vx'].append(self.last_odom_out.twist.twist.linear.x - self.last_odom_in.twist.twist.linear.x)
                self.innovation['vy'].append(self.last_odom_out.twist.twist.linear.y - self.last_odom_in.twist.twist.linear.y)

        if self.last_accel_in is not None and self.last_accel_out is not None:
            if abs((self.last_accel_in.header.stamp.sec + self.last_accel_in.header.stamp.nanosec * 1e-9) -
            (self.last_accel_out.header.stamp.sec + self.last_accel_out.header.stamp.nanosec * 1e-9)) < 1e-2:  # tolerance of 1 ms
                self.innovation['ax'].append(self.last_accel_out.accel.accel.linear.x - self.last_accel_in.accel.accel.linear.x)
                self.innovation['ay'].append(self.last_accel_out.accel.accel.linear.y - self.last_accel_in.accel.accel.linear.y)

    def get_stats(self, request=None, reponse=None):
        k = self.get_parameter('stats_var').value
        self.valid_ekf[k].mean_test(self.innovation[k])
        #self.valid_ekf[k].ttest_pwr(len(self.innovation[k]))
        self.valid_ekf[k].variance_test(self.innovation[k], window_size=20, normal_distrib=False)
        #self.valid_ekf[k].autocorrelation_test(self.innovation[k])
        print(f'Variable {k}')
        print(f"Test moy: \n{self.valid_ekf[k].mean_ttest}\n")
        #print(f"Puissance: \n{self.valid_ekf[k].mean_ttest_pwr}\n")
        print(f"Variance égale: \n{self.valid_ekf[k].var_p}\n")
        #print(f"Autocorrelation: \n{self.valid_ekf[k].acf}")
        return reponse
        
def main(args=None):
    rclpy.init(args=args)
    node = ekf_residue_tester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()