from setuptools import find_packages, setup


package_name = "agv_sim_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            ["launch/keyboard_teleop.launch.py", "launch/cmd_vel_test.launch.py"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="agv_sim",
    maintainer_email="user@example.com",
    description="Keyboard teleoperation and control tests for AGV simulation.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "keyboard_teleop = agv_sim_control.keyboard_teleop:main",
            "cmd_vel_test = agv_sim_control.cmd_vel_test:main",
        ],
    },
)
