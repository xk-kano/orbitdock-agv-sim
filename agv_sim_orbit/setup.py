from setuptools import find_packages, setup


package_name = "agv_sim_orbit"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            ["launch/orbit_mission.launch.py", "launch/full_mission.launch.py"],
        ),
        (
            f"share/{package_name}/config",
            ["config/orbit_mission.yaml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="agv_sim",
    maintainer_email="user@example.com",
    description="Target-relative orbit mission controller for AGV simulation.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "orbit_mission_controller = agv_sim_orbit.orbit_mission_controller:main",
        ],
    },
)
