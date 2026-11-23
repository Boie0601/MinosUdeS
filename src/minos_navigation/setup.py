from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'minos_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='simon',
    maintainer_email='simon@example.com',
    description='Navigation launch package for Minos using Nav2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'megageniale_demo = minos_navigation.megageniale_demo:main',
            'nav2_cancel_space = minos_navigation.nav2_cancel_space:main',
            'set_point = minos_navigation.set_point:main',
            'ur_publisher = minos_navigation.ur_publisher:main',
        ],
    },
)
