from launch import LaunchDescription
from launch_ros.actions import Node


# Partie matérielle du vrai robot (inclus par minos_bringup/robot.launch.py
# quand hardware:=true) :
#   /cmd_vel_state_mach -> plc_com -> PLC (moteurs)
#   PLC -> plc_com -> /motor_left_state + /motor_right_state
#   /motor_*_state -> motor_to_odom -> /odom + /joint_states
# Pour la simulation, voir sim_state_machine (pas de PLC).


def generate_launch_description():
    return LaunchDescription([
        # plc_com : serveur TCP vers le PLC.
        # Envoie les consignes des roues (ERPM) + le code d'état au PLC, et
        # republie le retour des moteurs et l'état du PLC sur ROS.
        # Applique aussi la limite de vitesse approuvée par la machine à états.
        Node(
            package='minos_hardware',
            executable='plc_com',
            name='plc_com',
            output='screen',
        ),

        # state_machine : machine à états du robot
        # (Start, Manuel, Autonome, Stop, Arret_Urgence).
        # Publie /robot_state, pilote les verrous du twist_mux et ne laisse
        # passer /cmd_vel vers /cmd_vel_state_mach qu'en Manuel ou Autonome.
        Node(
            package="minos_hardware",
            executable="state_machine",
            name="state_machine",
            output="screen",
            parameters=[{"use_sim_time": False}],
        ),

        # motor_to_odom : odométrie des roues.
        # /motor_left_state + /motor_right_state -> /odom (lu par l'EKF)
        # et /joint_states (rotation des roues dans RViz).
        Node(
            package='minos_hardware',
            executable='motor_to_odom',
            name='motor_to_odom',
            output='screen',
        ),
    ])
