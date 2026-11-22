from glob import glob
from setuptools import find_packages, setup
import os

package_name = 'minos_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Minos real robot PLC and wheel odometry interface',
    license='Apache-2.0',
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
