import os
from glob import glob

from setuptools import find_packages, setup

package_name = "minos_description"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=[package_name, f"{package_name}.*"]),
    install_requires=["setuptools"],
    zip_safe=True,
    author="Simon Lamontagne",
    description="Robot description and Gazebo simulation assets for Minos",
    license="Apache-2.0",
    tests_require=["pytest"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "world"), glob("world/*.sdf")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        *[
            (
                os.path.join("share", package_name, root),
                [os.path.join(root, f) for f in files],
            )
            for root, _, files in os.walk("meshes")
        ],
        # Modèle du robot (xacro) et ses maillages STL
        (
            os.path.join("share", package_name, "description", "minos_urdf"),
            [
                os.path.join(package_name, "description", "minos_urdf", "robot.urdf.xacro"),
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
