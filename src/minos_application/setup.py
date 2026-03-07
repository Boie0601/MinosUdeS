import os
from glob import glob

from setuptools import find_packages, setup

package_name = "minos_application"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=[package_name, f"{package_name}.*"]),
    install_requires=["setuptools"],
    zip_safe=True,
    author="Simon Lamontagne",
    description="Nav2 sim package with keyboard controller",
    license="Apache-2.0",
    tests_require=["pytest"],
     entry_points={
        "console_scripts": [
            "state_machine = minos_application.stateMach:main",
            "commander = minos_application.commander:main",
    #         "key_controller = minos_simulation_nav2.controller.key_controller:main",
    #         "first_controller = minos_simulation_nav2.controller.first_controller:main",
    #         "walls_detector = minos_simulation_nav2.detection.walls_detection:main",
         ],
     },
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        # (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "world"), glob("world/*.sdf")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        *[
            (
                os.path.join("share", package_name, root),
                [os.path.join(root, f) for f in files],
            )
            for root, _, files in os.walk("meshes")
        ],
        # URDF + config.json
        (
            os.path.join("share", package_name, "description", "minos_urdf"),
            [
                os.path.join(
                    package_name, "description", "minos_urdf", "minos_robot.xacro"
                ),
                os.path.join(
                    package_name, "description", "minos_urdf", "minos.urdf.xacro"
                ),
                os.path.join(
                    package_name,
                    "description",
                    "minos_urdf",
                    "minos.ros2_control.xacro",
                ),
                os.path.join(
                    package_name, "description", "minos_urdf", "minos.gazebo.xacro"
                ),
                os.path.join(package_name, "description", "minos_urdf", "config.json"),
            ],
        ),
        (
            os.path.join("share", package_name, "description", "minos_urdf", "assets"),
            glob(
                os.path.join(package_name, "description", "minos_urdf", "assets", "*")
            ),
        ),
    ],
)
