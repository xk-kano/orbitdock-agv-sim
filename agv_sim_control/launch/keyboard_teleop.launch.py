from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="/agv/cmd_vel",
                description="Twist command topic for the AGV.",
            ),
            Node(
                package="agv_sim_control",
                executable="keyboard_teleop",
                name="keyboard_teleop",
                output="screen",
                emulate_tty=True,
                parameters=[{"cmd_vel_topic": cmd_vel_topic}],
            ),
        ]
    )
