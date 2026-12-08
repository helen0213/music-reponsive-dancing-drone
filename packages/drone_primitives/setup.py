import os
from glob import glob

from setuptools import find_packages, setup

package_name = "drone_primitives"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*_launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TODO_YOUR_FULL_NAME",
    maintainer_email="TODO_YOUR_EMAIL_ADDRESS",
    description="Movement primitives, patterns and min-jerk trajectories for the dancing Duckiedrone.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "primitives_node = drone_primitives.primitives_node:main",
            "sim_runner = drone_primitives.sim_runner:main",
            "characterize = drone_primitives.characterize:main",
            "matrix_pose_bridge = drone_primitives.matrix_pose_bridge:main",
        ],
    },
)
