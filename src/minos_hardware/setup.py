from glob import glob
from setuptools import find_packages, setup
import os

package_name = 'minos_hardware'

# Installation du package Python minos_hardware (ament_python).

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    # Fichiers copiés dans install/share/minos_hardware (index ament,
    # package.xml et fichiers launch).
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Minos real robot PLC and wheel odometry interface',
    license='Apache-2.0',
    # Exécutables ROS 2 : ros2 run minos_hardware <nom>
    #   plc_com           : communication TCP avec le PLC (moteurs)
    #   motor_to_odom     : odométrie des roues (/odom, /joint_states)
    #   state_machine     : machine à états du vrai robot (avec PLC)
    #   sim_state_machine : machine à états pour la simulation (sans PLC)
    #   key_controller    : téléopération au clavier
    entry_points={
        'console_scripts': [
            'plc_com = minos_hardware.plc_com:main',
            'motor_to_odom = minos_hardware.motor_to_odom:main',
            'state_machine = minos_hardware.stateMach:main',
            'sim_state_machine = minos_hardware.sim_state_machine:main',
            'key_controller = minos_hardware.key_controller:main',

        ],
    },
)
