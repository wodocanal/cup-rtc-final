from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    axes = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
    defaults = dict(zip(axes, ('0.162', '0', '0.039', '3.14159265359', '0', '3.14159265359')))
    defaults.update(range_bias_m='0.385', rear_half_angle_deg='74.0', publish_tf='true',
                    lidar_port='/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_f0cee5ac365aee1196638ddc8ffcc75d-if00-port0')
    transform = ['--frame-id', 'base_link', '--child-frame-id', 'laser']
    for axis in axes:
        transform.extend(['--' + axis, LaunchConfiguration(axis)])
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=transform,
             condition=IfCondition(LaunchConfiguration('publish_tf'))),
        Node(package='sllidar_ros2', executable='sllidar_node', output='screen',
             remappings=[('scan', 'scan_raw')], parameters=[{
                 'channel_type': 'serial', 'serial_port': LaunchConfiguration('lidar_port'),
                 'serial_baudrate': 460800, 'frame_id': 'laser', 'scan_mode': 'Standard',
                 'angle_compensate': True, 'inverted': False}]),
        Node(package='rover_lidar', executable='filter_scan', output='screen', parameters=[{
            k: ParameterValue(LaunchConfiguration(k), value_type=float)
            for k in ('roll', 'pitch', 'yaw', 'rear_half_angle_deg', 'range_bias_m')}]),
    ])
