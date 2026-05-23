import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    orbit_share = get_package_share_directory("agv_sim_orbit")

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    launch_sim = LaunchConfiguration("launch_sim")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("launch_sim", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="true"),
            LogInfo(
                msg=(
                    "full_mission: launching complete flow: Gazebo, SLAM Toolbox, "
                    "Nav2, RViz, CAD ring pose estimator, and orbit mission controller."
                )
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(orbit_share, "launch", "orbit_mission.launch.py")
                ),
                launch_arguments={
                    "launch_sim": launch_sim,
                    "gui": gui,
                    "rviz": rviz,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "use_nav2": "true",
                    "launch_perception": "true",
                    "use_agv_cad_pose_estimator": "true",
                }.items(),
            ),
        ]
    )
