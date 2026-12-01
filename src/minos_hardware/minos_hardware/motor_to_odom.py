#!/usr/bin/env python3
import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import TransformStamped

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from minos_hardware.config.constants import (
    DISTANCE_ENTRE_ROUES,
    GEAR_RATIO,
    LEFT_CAN_ID,
    POLE_PAIRS,
    RAYON_ROUE,
    RIGHT_CAN_ID,
)
from minos_interfaces.msg import MotorState

# ------------------------------------------------------------------
# Odométrie des roues :
#   /motor_left_state + /motor_right_state (plc_com) -> /odom + /joint_states
# La TF odom -> base_footprint n'est PAS publiée ici : c'est l'EKF
# (minos_localization) qui la publie à partir de /odom et /imu/data.
# ------------------------------------------------------------------

# s, si aucun retour moteur n'est reçu pendant ce délai, on considère que les
# roues sont arrêtées.
MOTOR_TIMEOUT = 0.2


class MotorStateToOdom(Node):
    def __init__(self):
        super().__init__("motor_state_to_odom")

        # ---- Paramètres ----
        # Frames de l'odométrie (header.frame_id et child_frame_id de /odom)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")

        left_motor_state_topic = "/motor_left_state"
        right_motor_state_topic = "/motor_right_state"

        odom_topic = "/odom"
        joint_topic = "/joint_states"

        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value

        publish_rate_hz = 100.0
        # Âge max. d'un message moteur (utilisé seulement par state_is_fresh,
        # qui n'est pas appelé actuellement)
        self.stale_timeout_sec = 0.5

        # ---- État ----
        # Dernier retour reçu pour chaque moteur et heure de réception (watchdog)
        self.left_state: Optional[MotorState] = None
        self.right_state: Optional[MotorState] = None
        self.last_left_rx_time = 0.0
        self.last_right_rx_time = 0.0

        # Pose intégrée du robot dans le repère odom (m, m, rad)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_time = self.get_clock().now()

        # ---- Joint States (rotation des roues dans RViz) ----
        # motor_position_is_motor_side : pas utilisé actuellement.
        self.motor_position_is_motor_side = True
        # Noms des joints des roues dans l'URDF (minos_description) :
        # roue_2 = roue gauche, roue_1 = roue droite.
        self.left_wheel_joint_name = "roue_2_joint"
        self.right_wheel_joint_name = "roue_1_joint"

        # Signe à inverser si une roue tourne à l'envers dans RViz
        self.left_joint_sign = 1.0
        self.right_joint_sign = 1.0

        # Angle cumulé de chaque roue (rad)
        self.left_joint_pos = 0.0
        self.right_joint_pos = 0.0
        # ---- Interfaces ROS ----
        self.sub_left_wheel = self.create_subscription(
            MotorState, left_motor_state_topic, self.left_motor_state_callback, 20
        )

        self.sub_right_wheel = self.create_subscription(
            MotorState, right_motor_state_topic, self.right_motor_state_callback, 20
        )

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 20)
        # Pas de TF odom -> base_footprint ici : c'est l'EKF qui la publie.
        # self.tf_broadcaster = TransformBroadcaster(self)
        self.joint_state_pub = self.create_publisher(JointState, joint_topic, 20)

        # L'odométrie est calculée et publiée à fréquence fixe (100 Hz),
        # indépendamment de la fréquence des retours moteur.
        self.timer = self.create_timer(1.0 / publish_rate_hz, self.publish_odom)

        self.get_logger().info(
            f"Publishing odom from {left_motor_state_topic} + {right_motor_state_topic} -> {odom_topic}, "
            f"left_id=0x{LEFT_CAN_ID:X}, right_id=0x{RIGHT_CAN_ID:X}"
        )

    def left_motor_state_callback(self, msg: MotorState):
        self.left_state = msg
        self.last_left_rx_time = time.monotonic()
        # self.get_logger().info(
        #     f"Moteur GAUCHE - ID: {msg.can_id} | RPM: {msg.spd_erpm:.2f} | Temp: {msg.temp_c}°C")

    def right_motor_state_callback(self, msg: MotorState):
        self.right_state = msg
        self.last_right_rx_time = time.monotonic()
        # self.get_logger().info(
        #     f"Moteur DROIT  - ID: {msg.can_id} | RPM: {msg.spd_erpm:.2f} | Temp: {msg.temp_c}°C")

    def erpm_to_wheel_linear_speed(self, spd_erpm: float) -> float:
        """
        Convertit la vitesse électrique du moteur CubeMars (ERPM) en vitesse
        linéaire de la roue (m/s). Pas utilisé actuellement.
        """
        rpm_mech = spd_erpm / POLE_PAIRS / GEAR_RATIO
        omega = rpm_mech * 2.0 * math.pi / 60.0
        v = omega * RAYON_ROUE
        return v

    # True si le message moteur a moins de stale_timeout_sec secondes.
    # Pas utilisé actuellement (le watchdog de publish_odom le remplace).
    def state_is_fresh(self, msg: MotorState) -> bool:
        msg_time = Time.from_msg(msg.stamp)
        age = (self.get_clock().now() - msg_time).nanoseconds * 1e-9
        return age <= self.stale_timeout_sec

    def erpm_to_wheel_angular_speed(self, spd_erpm: float) -> float:
        """
        Convertit la vitesse électrique du moteur (ERPM) en vitesse angulaire
        de la roue (rad/s) : ERPM -> RPM moteur (/ POLE_PAIRS) -> RPM roue
        (/ GEAR_RATIO) -> rad/s.
        """
        rpm_mech = spd_erpm / POLE_PAIRS / GEAR_RATIO
        omega = rpm_mech * 2.0 * math.pi / 60.0
        return omega

    def publish_joint_states(self, now, dt: float, left_vel: float, right_vel: float):
        # left_vel / right_vel : vitesses angulaires des roues en rad/s.
        # La position des joints est obtenue en intégrant la vitesse.

        self.left_joint_pos += left_vel * dt
        self.right_joint_pos += right_vel * dt

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = [self.left_wheel_joint_name, self.right_wheel_joint_name]
        js.position = [
            self.left_joint_sign * self.left_joint_pos,
            self.right_joint_sign * self.right_joint_pos,
        ]
        js.velocity = [
            self.left_joint_sign * left_vel,
            self.right_joint_sign * right_vel,
        ]
        js.effort = []

        self.joint_state_pub.publish(js)

    def publish_odom(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        self.last_time = now

        # Il faut le retour des deux roues
        if self.left_state is None or self.right_state is None:
            return

        # Watchdog : si le retour moteur n'arrive plus (Stop du PLC, arrêt d'urgence,
        # connexion perdue), on considère une vitesse nulle au lieu d'intégrer la
        # dernière vitesse reçue à l'infini.
        # On continue de publier /odom (vitesse nulle) pour que l'EKF ne continue
        # pas sur sa dernière vitesse.
        t = time.monotonic()
        if (
            t - self.last_left_rx_time > MOTOR_TIMEOUT
            or t - self.last_right_rx_time > MOTOR_TIMEOUT
        ):
            self.get_logger().warn(
                "Motor feedback timeout, assuming zero velocity",
                throttle_duration_sec=1.0,
            )
            left_w = right_w = 0.0
        else:
            left_w = self.erpm_to_wheel_angular_speed(self.left_state.spd_erpm)
            right_w = self.erpm_to_wheel_angular_speed(self.right_state.spd_erpm)

        # Vitesses linéaires des roues (m/s)
        v_left = left_w * RAYON_ROUE
        v_right = right_w * RAYON_ROUE

        # Publie les joint states pour RViz / robot_state_publisher
        self.publish_joint_states(now, dt, left_w, right_w)

        # Cinématique différentielle : vitesse des roues -> (v, w) du robot
        v = 0.5 * (v_left + v_right)
        w = (v_right - v_left) / DISTANCE_ENTRE_ROUES

        # Intégration de la pose
        self.yaw += w * dt
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt

        # yaw -> quaternion (rotation autour de z seulement)
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        # ---- Publication de l'odométrie ----
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        # La vitesse est exprimée dans child_frame_id (base_footprint par défaut)
        odom.twist.twist.linear.x = v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = w

        # Covariances : valeurs de départ simples, à ajuster.
        # Méthode : mesurer l'erreur typique de chaque valeur, puis la mettre
        # au carré (covariance = écart-type²).
        # Note : l'EKF (minos_localization/config/ekf.yaml) n'utilise que vx et
        # vy de /odom ; la pose sert seulement à l'affichage / au debug.
        # BIG = valeur non mesurée (on dit à l'EKF de ne pas s'y fier).

        BIG = 1e3

        # Covariance de la pose (x, y, z, roll, pitch, yaw)
        odom.pose.covariance = [0.0] * 36
        odom.pose.covariance[0] = 0.03**2  # x
        odom.pose.covariance[7] = 0.03**2  # y
        odom.pose.covariance[14] = BIG  # z (non mesuré)
        odom.pose.covariance[21] = BIG  # roll (non mesuré)
        odom.pose.covariance[28] = BIG  # pitch (non mesuré)
        odom.pose.covariance[35] = BIG  # yaw (dérive vite, l'IMU est plus fiable)

        # Covariance de la vitesse (vx, vy, vz, vroll, vpitch, vyaw)
        odom.twist.covariance = [0.0] * 36
        odom.twist.covariance[0] = 0.02**2  # vx
        odom.twist.covariance[7] = 0.01**2  # vy = 0 (contrainte d'un robot différentiel, il ne glisse pas de côté)
        odom.twist.covariance[14] = BIG  # vz (non mesuré)
        odom.twist.covariance[21] = BIG  # vroll (non mesuré)
        odom.twist.covariance[28] = BIG  # vpitch (non mesuré)
        odom.twist.covariance[35] = 10.0  # wz (peu fiable : glissement des roues en rotation)

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = MotorStateToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
