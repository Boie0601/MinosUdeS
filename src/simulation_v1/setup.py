import os
from glob import glob # <--- Add this import
from setuptools import find_packages, setup

package_name = 'simulation_v1'
data_files = []
data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
data_files.append(('share/' + package_name + '/launch', ['launch/simulation_v1_launch.py']))
data_files.append(('share/' + package_name + '/worlds', ['worlds/my_world.wbt']))
data_files.append(('share/' + package_name + '/resource', ['resource/my_robot.urdf']))
data_files.append(('share/' + package_name, ['package.xml']))

# --- START OF CHANGES ---

# Install the URDF file directly into 'share/simulation_v1/resource/'
# (This is good as is if my_robot.urdf is directly in the resource folder)
data_files.append((os.path.join('share', package_name, 'resource'), glob('resource/my_robot.urdf')))

# Install the 'assets' folder and its contents into 'share/simulation_v1/resource/assets/'
data_files.append((os.path.join('share', package_name, 'resource', 'assets'), glob('resource/assets/*')))
# --- END OF CHANGES ---

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user.name@mail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'my_robot_driver = simulation_v1.my_robot_driver:main',
            'key_controller = simulation_v1.key_controller:main',
        ],
    },
)