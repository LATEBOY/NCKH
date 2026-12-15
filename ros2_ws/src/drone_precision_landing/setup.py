from glob import glob
import os
from setuptools import find_packages, setup

package_name = "drone_precision_landing"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Drone NCKH Team",
    maintainer_email="lateboy@example.com",
    description="Precision landing and multi-pad mapping for Drone NCKH Stage A",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vision_node = drone_precision_landing.vision_node:main",
            "landmark_map_node = drone_precision_landing.landmark_map_node:main",
            "mission_state_machine = drone_precision_landing.mission_state_machine:main",
            "synthetic_camera_node = drone_precision_landing.synthetic_camera_node:main",
        ],
    },
)
