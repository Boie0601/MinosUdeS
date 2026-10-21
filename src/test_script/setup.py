from setuptools import find_packages, setup

package_name = 'test_script'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='minosipc',
    maintainer_email='lams0701@usherbrooke.ca',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'quaternion_2_eueler = test_script.quaternion_2_eueler:main',
            'ekf_residue_tester = test_script.ekf_residue_tester:main',
        ],
    },
)
