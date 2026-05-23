import os
from glob import glob

from setuptools import find_packages, setup


package_name = "agv_sim_fixed_pose"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/rviz", glob("rviz/*.rviz")),
        (f"share/{package_name}/worlds", glob("worlds/*.world")),
        (
            f"share/{package_name}/models/fixed_pose_target",
            glob("models/fixed_pose_target/*"),
        ),
        (
            f"share/{package_name}/models/fixed_pose_camera",
            glob("models/fixed_pose_camera/*"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="agv_sim",
    maintainer_email="user@example.com",
    description="Standalone fixed-camera rotating target pose estimation experiment.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "fixed_camera_pose_estimator = agv_sim_fixed_pose.fixed_camera_pose_estimator:main",
        ],
    },
)
