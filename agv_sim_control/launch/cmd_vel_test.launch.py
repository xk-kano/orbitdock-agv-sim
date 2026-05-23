from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    linear_speed = LaunchConfiguration("linear_speed")
    angular_speed = LaunchConfiguration("angular_speed")
    segment_duration = LaunchConfiguration("segment_duration")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="/agv/cmd_vel",
                description="Twist command topic for the AGV.",
            ),
            DeclareLaunchArgument(
                "linear_speed",
                default_value="0.45",
                description="Forward test speed in m/s.",
            ),
            DeclareLaunchArgument(
                "angular_speed",
                default_value="0.80",
                description="Rotation test speed in rad/s.",
            ),
            DeclareLaunchArgument(
                "segment_duration",
                default_value="2.0",
                description="Duration of each test segment in seconds.",
            ),
            Node(
                package="agv_sim_control",
                executable="cmd_vel_test",
                name="cmd_vel_test",
                output="screen",
                parameters=[
                    {
                        "cmd_vel_topic": cmd_vel_topic,
                        "linear_speed": linear_speed,
                        "angular_speed": angular_speed,
                        "segment_duration": segment_duration,
                    }
                ],
            ),
        ]
    )
