from glob import glob
import os
from setuptools import find_packages, setup

package_name = "d_task_sim"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.world")),
        ("share/" + package_name + "/models/d_iris", glob("models/d_iris/*")),
        ("share/" + package_name + "/models/car_platform", glob("models/car_platform/*")),
        ("share/" + package_name + "/models/payload", glob("models/payload/*")),
        ("share/" + package_name + "/scripts", glob("scripts/*.sh") + glob("scripts/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="d_task_sim",
    maintainer_email="d-task@example.com",
    description="2026 NUEDC D task: PX4 SITL + Gazebo Classic + ROS 2 simulation",
    license="MIT",
    entry_points={
        "console_scripts": [
            "d_task_node = d_task_sim.node:main",
        ],
    },
)
