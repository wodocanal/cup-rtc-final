from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    parameters = {
        "angle_only": ("false", bool),
        "enabled": ("false", bool),
        "target_distance": ("0.50", float),
        "right_speed": ("0.16", float),
        "duration": ("5.0", float),
    }
    return LaunchDescription(
        [
            *[
                DeclareLaunchArgument(k, default_value=v[0])
                for k, v in parameters.items()
            ],
            Node(
                package="frob_base",
                executable="wall_follow.py",
                output="screen",
                parameters=[
                    {
                        k: ParameterValue(LaunchConfiguration(k), value_type=t)
                        for k, (_, t) in parameters.items()
                    }
                ],
                remappings=[("wall_follow/cmd_vel", "cmd_vel")],
            ),
        ]
    )
