import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    orbit_share = get_package_share_directory("agv_sim_orbit")
    bringup_share = get_package_share_directory("agv_sim_bringup")
    navigation_share = get_package_share_directory("agv_sim_navigation")
    fixed_pose_share = get_package_share_directory("agv_sim_fixed_pose")

    launch_sim = LaunchConfiguration("launch_sim")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_nav2 = LaunchConfiguration("use_nav2")
    launch_perception = LaunchConfiguration("launch_perception")
    use_agv_cad_pose_estimator = LaunchConfiguration("use_agv_cad_pose_estimator")
    autostart = LaunchConfiguration("autostart")
    orbit_params_file = LaunchConfiguration("orbit_params_file")
    agv_cad_pose_params_file = LaunchConfiguration("agv_cad_pose_params_file")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    slam_params_file = LaunchConfiguration("slam_params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_sim", default_value="true"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("use_nav2", default_value="true"),
            DeclareLaunchArgument("launch_perception", default_value="true"),
            DeclareLaunchArgument("use_agv_cad_pose_estimator", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument(
                "orbit_params_file",
                default_value=os.path.join(orbit_share, "config", "orbit_mission.yaml"),
            ),
            DeclareLaunchArgument(
                "agv_cad_pose_params_file",
                default_value=os.path.join(
                    fixed_pose_share, "config", "agv_target_pose.yaml"
                ),
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=os.path.join(navigation_share, "config", "nav2_params.yaml"),
            ),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=os.path.join(
                    navigation_share, "config", "slam_toolbox_online_async.yaml"
                ),
            ),
            LogInfo(
                condition=IfCondition(use_nav2),
                msg=(
                    "orbit_mission: use_nav2=true, launching Gazebo + SLAM Toolbox "
                    "+ Nav2 + RViz before starting orbit mission."
                ),
            ),
            LogInfo(
                condition=UnlessCondition(use_nav2),
                msg=(
                    "orbit_mission: use_nav2=false, SLAM/Nav2 are disabled; "
                    "only Gazebo/perception/direct orbit control will be launched."
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(navigation_share, "launch", "slam_nav.launch.py")
                ),
                condition=IfCondition(use_nav2),
                launch_arguments={
                    "launch_sim": launch_sim,
                    "gui": gui,
                    "rviz": rviz,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "nav2_params_file": nav2_params_file,
                    "slam_params_file": slam_params_file,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, "launch", "agv_warehouse.launch.py")
                ),
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            launch_sim,
                            "' == 'true' and '",
                            use_nav2,
                            "' == 'false'",
                        ]
                    )
                ),
                launch_arguments={"gui": gui}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(fixed_pose_share, "launch", "agv_target_pose.launch.py")
                ),
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            launch_perception,
                            "' == 'true' and '",
                            use_agv_cad_pose_estimator,
                            "' == 'true'",
                        ]
                    )
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "params_file": agv_cad_pose_params_file,
                }.items(),
            ),
            Node(
                package="agv_sim_orbit",
                executable="orbit_mission_controller",
                name="orbit_mission_controller",
                output="screen",
                parameters=[
                    orbit_params_file,
                    {
                        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                        "use_nav2_approach_return": ParameterValue(
                            use_nav2, value_type=bool
                        ),
                    },
                ],
            ),
        ]
    )
