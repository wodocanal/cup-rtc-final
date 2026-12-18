from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0'),
        DeclareLaunchArgument('publish_tf', default_value='false'),
        Node(
            package='rover_wheel_controller', executable='base_node', output='screen',
            parameters=[{'port': LaunchConfiguration('port'),
                         'publish_tf': ParameterValue(LaunchConfiguration('publish_tf'), value_type=bool)}],
            remappings=[('odom', '/wheel/odometry')], respawn=True, respawn_delay=2.0,
        ),
    ])
