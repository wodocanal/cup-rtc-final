from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration

    def param(name, kind):
        return ParameterValue(arg(name), value_type=kind)

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_DOMAIN_ID", "144"),
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            *[
                DeclareLaunchArgument(k, default_value=v)
                for k, v in dict(
                    rviz="true",
                    angle_only="false",
                    initial_yaw_deg="12.0",
                    distance="0.50",
                    right_speed="0.16",
                ).items()
            ],
            Node(
                package="frob_sim",
                executable="wall_arena",
                namespace="sim",
                parameters=[
                    {k: param(k, float) for k in ["distance", "initial_yaw_deg"]}
                ],
            ),
            Node(package="frob_base", executable="filter_scan", namespace="sim"),
            Node(
                package="frob_base",
                executable="wall_follow.py",
                namespace="sim",
                parameters=[
                    dict(
                        enabled=True,
                        target_distance=0.74,
                        duration=60.0,
                        angle_only=param("angle_only", bool),
                        right_speed=param("right_speed", float),
                    )
                ],
                remappings=[("wall_follow/cmd_vel", "cmd_vel")],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                condition=IfCondition(arg("rviz")),
                arguments=[
                    "-d",
                    str(
                        Path(get_package_share_directory("frob_sim"))
                        / "config/arena.rviz"
                    ),
                ],
            ),
        ]
    )
