from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = {'enabled': ('false', bool), 'target_distance': ('0.40', float),
              'right_speed': ('0.10', float), 'duration': ('5.0', float),
              'angle_only': ('false', bool)}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v[0]) for k, v in params.items()],
        Node(package='rover_wall_follow', executable='wall_follow.py', output='screen',
             parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=t)
                          for k, (_, t) in params.items()}],
             remappings=[('wall_follow/cmd_vel', 'cmd_vel')]),
    ])
