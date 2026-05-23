import os

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    params_file = LaunchConfiguration("params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    use_sim_time = LaunchConfiguration("use_sim_time")

    share_dir = get_package_share_directory("agv_sim_fixed_pose")
    gazebo_share = get_package_share_directory("agv_sim_gazebo")
    gazebo_prefix = get_package_prefix("agv_sim_gazebo")
    world_file = os.path.join(share_dir, "worlds", "fixed_camera_target.world")

    gazebo_model_path = os.pathsep.join(
        filter(
            None,
            [
                os.path.join(share_dir, "models"),
                os.path.join(gazebo_share, "models"),
                os.environ.get("GAZEBO_MODEL_PATH"),
            ],
        )
    )
    gazebo_plugin_path = os.pathsep.join(
        filter(
            None,
            [os.path.join(gazebo_prefix, "lib"), os.environ.get("GAZEBO_PLUGIN_PATH")],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(share_dir, "config", "fixed_camera_pose.yaml"),
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=os.path.join(
                    share_dir, "rviz", "agv_cad_match_debug.rviz"
                ),
            ),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
            SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", gazebo_plugin_path),
            ExecuteProcess(
                cmd=[
                    "gzserver",
                    "--verbose",
                    world_file,
                    "-s",
                    "libgazebo_ros_init.so",
                ],
                output="screen",
            ),
            ExecuteProcess(cmd=["gzclient"], output="screen", condition=IfCondition(gui)),
            Node(
                package="agv_sim_fixed_pose",
                executable="fixed_camera_pose_estimator",
                name="fixed_camera_pose_estimator",
                output="screen",
                parameters=[
                    params_file,
                    {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="agv_cad_match_debug_rviz",
                output="screen",
                arguments=["-d", rviz_config],
                condition=IfCondition(rviz),
            ),
        ]
    )
