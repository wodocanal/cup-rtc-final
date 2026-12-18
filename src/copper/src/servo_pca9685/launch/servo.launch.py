from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='5'),
        DeclareLaunchArgument('i2c_address', default_value='64'),  # 0x40
        DeclareLaunchArgument('channel', default_value='0'),
        DeclareLaunchArgument('frequency', default_value='50.0'),
        DeclareLaunchArgument('min_angle', default_value='0.0'),
        DeclareLaunchArgument('max_angle', default_value='180.0'),
        DeclareLaunchArgument('min_pulse_us', default_value='500.0'),
        DeclareLaunchArgument('max_pulse_us', default_value='2500.0'),
        DeclareLaunchArgument('zero_angle', default_value='110.0'),
        Node(
            package='servo_pca9685',
            executable='servo_pca9685_node',
            name='servo_pca9685',
            output='screen',
            parameters=[{
                'i2c_bus': ParameterValue(LaunchConfiguration('i2c_bus'), value_type=int),
                'i2c_address': ParameterValue(LaunchConfiguration('i2c_address'), value_type=int),
                'channel': ParameterValue(LaunchConfiguration('channel'), value_type=int),
                'frequency': ParameterValue(LaunchConfiguration('frequency'), value_type=float),
                'min_angle': ParameterValue(LaunchConfiguration('min_angle'), value_type=float),
                'max_angle': ParameterValue(LaunchConfiguration('max_angle'), value_type=float),
                'min_pulse_us': ParameterValue(LaunchConfiguration('min_pulse_us'), value_type=float),
                'max_pulse_us': ParameterValue(LaunchConfiguration('max_pulse_us'), value_type=float),
                'zero_angle': ParameterValue(LaunchConfiguration('zero_angle'), value_type=float),
            }],
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
