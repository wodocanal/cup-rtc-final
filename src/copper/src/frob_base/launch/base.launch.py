from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('frob_base')) / 'config' / 'base.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz on this machine'),
        DeclareLaunchArgument('port', default_value='/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('wheel_feedback_topic', default_value=''),
        DeclareLaunchArgument('odom_topic', default_value='odom'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        Node(package='frob_base', executable='base_node', output='screen',
             parameters=[{'port': LaunchConfiguration('port'),
                          'publish_tf': ParameterValue(LaunchConfiguration('publish_tf'), value_type=bool)}],
             remappings=[('odom', LaunchConfiguration('odom_topic'))],
             respawn=True, respawn_delay=2.0),
        Node(package='frob_base', executable='web_panel', output='screen',
             parameters=[{'wheel_feedback_topic': ParameterValue(LaunchConfiguration('wheel_feedback_topic'), value_type=str)}],
             condition=IfCondition(LaunchConfiguration('web'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(config)],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
