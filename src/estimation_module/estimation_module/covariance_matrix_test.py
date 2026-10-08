#!/usr/bin/env python3
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Accel, Pose, Twist, AccelWithCovarianceStamped
from sensors_msgs.msg import IMU
from tf_transformations import euler_from_quaternion

"""
Ce script permet de calculer les valeurs de covariances pour chaque les variables d'état du robot (x, y, yaw et leurs dérivés).

Le calcul peut se faire pour avoir la covariance pour les capteurs ou de l'EKF.


"""


class variable_state:
    def __init__(self, ref):
        self.ref = ref
        self.N = 0
        self.mean = 0.0
        self.M2 = 0.0
        self.variance = -1.0

    def update_ref(self, ref):
        self.ref = ref
        self.N = 0
        self.mean = 0.0
        self.M2 = 0.0
        self.variance = -1.0

    def update_variance(self, meas): # Welford's algorithm 
        error = self.ref - meas

        self.N += 1

        delta = error - self.mean
        self.mean += delta / self.N
        delta2 = error - self.mean
        self.M2 += delta * delta2

        if self.N > 1:
            self.variance = self.M2 / (self.N - 1)


class covariance_getter(Node):
    def __init__(self):
        super().__init__("covariance_getter")
        self.get_logger().info("cavariance getter node started ")

        self.observable_state = ["x", "y", "yaw", "vx", "vy", "d_yaw", "ax", "ay"]
        self.declare_parameter(self.observable_state[0], 5.0)
        self.declare_parameter(self.observable_state[1], 5.0)
        self.declare_parameter(self.observable_state[2], 90.0)
        self.declare_parameter(self.observable_state[3], 5.0)
        self.declare_parameter(self.observable_state[4], 5.0)
        self.declare_parameter(self.observable_state[5], 5.0)
        self.declare_parameter(self.observable_state[6], 5.0)
        self.declare_parameter(self.observable_state[7], 5.0)
        self.state_ref = {state: float(self.get_parameter(state).value) for state in self.observable_state}
        self.state_variance = {state: variable_state(self.state_ref[state]) for state in self.observable_state}
        self.state_current_value = {state: None for state in self.observable_state}

        self.pose_covariance_pub = self.create_publisher(Pose, '/covariance/pose', 1)
        self.twist_covariance_pub = self.create_publisher(Twist, '/covariance/twist', 1)
        self.accel_covariance_pub = self.create_publisher(Accel, '/covariance/accel', 1)

        self.create_subscription(Odometry, '/odometry/filtered', self._on_robot_odom, 1)
        self.create_subscription(AccelWithCovarianceStamped, '/accel/filtered', self._on_robot_accel, 1)
        self.create_subscription(IMU, '/imu_data', self._on_imu, 1)
        self.create_subscription(Odomtery, '/odom', self._on_wheel_odom, 1)
        
    def _on_robot_odom(self, odom):
        self.state_current_value['x'] = odom.pose.pose.position.x
        self.state_current_value['y'] = odom.pose.pose.position.y
        orientation = odom.pose.pose.orientation
        self.state_current_value['yaw'] = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])[-1]
        self.state_current_value['vx'] = odom.twist.twist.linear.x
        self.state_current_value['vy'] = odom.twist.twist.linear.y
        self.state_current_value['d_yaw'] = odom.twist.twist.angular.z
        self.update_covariance(['x', 'y', 'yaw', 'vx', 'vy', 'd_yaw'])
        self.publish_pose_covariance()
        self.publish_twist_covariance()
    
    def _on_robot_accel(self, accel):
        self.state_current_value["ax"] = accel.accel.accel.linear.x
        self.state_current_value["ay"] = accel.accel.accel.linear.y
        self.update_covariance(['ax', 'ay'])
        self.publish_accel_covariance()
    
    def _on_imu(self, msg):
        orientation = msg.orientation
        self.state_current_value['yaw'] = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])[-1]
        self.state_current_value['d_yaw'] = msg.angular_velocity.z
        self.state_current_value['ax'] = msg.linear_acceleration.x
        self.state_current_value['ay'] = msg.linear_acceleration.y
        self.update_covariance(['yaw', 'd_yaw', 'ax', 'ay'])
        self.publish_pose_covariance()
        self.publish_twist_covariance()
        self.publish_accel_covariance()

    def _on_wheel_odom(self, msg):
        self.state_current_value['x'] = msg.pose.pose.position.x
        self.state_current_value['y'] = msg.pose.pose.position.y
        self.update_covariance(['x', 'y'])
        self.publish_pose_covariance()

    def update_covariance(self, state_name:list[str]):
        for state in state_name: #self.observable_state:
            if state not in self.observable_state:
                self.get_logger().info('Tried to update a state not observed')
                return
            new_ref_value = float(self.get_parameter(state).value)
            if self.state_ref[state] != new_ref_value:
                self.state_variance[state].update_ref(new_ref_value)
                self.state_ref[state] = new_ref_value
            if self.state_current_value[state] is not None:
                self.state_variance[state].update_variance(self.state_current_value[state])

    def publish_pose_covariance():
        pose_covariance = Pose()
        pose_covariance.position.x = self.state_variance["x"].variance
        pose_covariance.position.y = self.state_variance["y"].variance
        pose_covariance.orientation.z = self.state_variance["yaw"].variance
        self.pose_covariance_pub.publish(pose_covariance)

    def publish_twist_covariance():
        twist_covariance = Twist()
        twist_covariance.linear.x = self.state_variance["vx"].variance
        twist_covariance.linear.y = self.state_variance["vy"].variance
        twist_covariance.angular.z = self.state_variance["d_yaw"].variance
        self.twist_covariance_pub.publish(twist_covariance)

    def publish_accel_covariance():
        accel_covariance = Accel()
        accel_covariance.linear.x = self.state_variance["ax"].variance
        accel_covariance.linear.y = self.state_variance["ay"].variance
        self.accel_covariance_pub.publish(accel_covariance)
        
        
def main(args=None):
    rclpy.init(args=args)
    node = covariance_getter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()