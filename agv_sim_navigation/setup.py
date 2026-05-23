from setuptools import find_packages, setup


package_name = "agv_sim_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            [
                "launch/slam_mapping.launch.py",
                "launch/slam_nav.launch.py",
            ],
        ),
        (
            f"share/{package_name}/config",
            [
                "config/nav2_params.yaml",
                "config/slam_toolbox_online_async.yaml",
            ],
        ),
        (
            f"share/{package_name}/rviz",
            [
                "rviz/agv_slam.rviz",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="agv_sim",
    maintainer_email="user@example.com",
    description="SLAM and navigation bringup for AGV simulation.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "cmd_vel_relay = agv_sim_navigation.cmd_vel_relay:main",
        ],
    },
)
