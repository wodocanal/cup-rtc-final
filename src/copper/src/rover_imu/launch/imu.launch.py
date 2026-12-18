from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bus', default_value='/dev/i2c-1'),
        DeclareLaunchArgument('address', default_value='104', description='104 or 105 (AD0 high)'),
        Node(package='rover_imu', executable='mpu6050_node', output='screen', parameters=[{
            'bus': ParameterValue(LaunchConfiguration('bus'), value_type=str),
            'address': ParameterValue(LaunchConfiguration('address'), value_type=int),
        }]),
    ])
