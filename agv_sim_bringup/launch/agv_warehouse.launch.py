import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    description_share = get_package_share_directory("agv_sim_description")
    description_prefix = get_package_prefix("agv_sim_description")
    gazebo_share = get_package_share_directory("agv_sim_gazebo")
    gazebo_prefix = get_package_prefix("agv_sim_gazebo")

    robot_xacro = os.path.join(
        description_share, "urdf", "agv_pro_home.urdf.xacro"
    )
    world_file = os.path.join(gazebo_share, "worlds", "agv_warehouse.world")

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro", " ", robot_xacro]),
            value_type=str,
        )
    }

    gazebo_model_path = os.pathsep.join(
        filter(
            None,
            [
                os.path.join(gazebo_share, "models"),
                os.path.join(description_prefix, "share"),
                os.environ.get("GAZEBO_MODEL_PATH"),
            ],
        )
    )
    gazebo_plugin_path = os.pathsep.join(
        filter(
            None,
            [
                os.path.join(gazebo_prefix, "lib"),
                os.environ.get("GAZEBO_PLUGIN_PATH"),
            ],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="Start gzclient GUI. Keep false for stable headless simulation.",
            ),
            SetEnvironmentVariable(
                name="GAZEBO_MODEL_PATH",
                value=gazebo_model_path,
            ),
            SetEnvironmentVariable(
                name="GAZEBO_PLUGIN_PATH",
                value=gazebo_plugin_path,
            ),
            ExecuteProcess(
                cmd=[
                    "gzserver",
                    "--verbose",
                    world_file,
                    "-s",
                    "libgazebo_ros_init.so",
                    "-s",
                    "libgazebo_ros_factory.so",
                ],
                output="screen",
            ),
            ExecuteProcess(
                cmd=["gzclient"],
                output="screen",
                condition=IfCondition(gui),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[robot_description],
            ),
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-entity",
                    "agv_pro_home",
                    "-x",
                    "-5.0",
                    "-y",
                    "-3.25",
                    "-z",
                    "0.0",
                    "-Y",
                    "0.0",
                ],
                output="screen",
            ),
        ]
    )
