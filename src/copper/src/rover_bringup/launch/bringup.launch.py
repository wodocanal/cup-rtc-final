"""Start the complete local rover hardware stack."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration
    def launch(package, filename):
        return PythonLaunchDescriptionSource(
            get_package_share_directory(package) + '/launch/' + filename)
    names = {
        'base': 'true',
        'imu': 'true',
        'lidar': 'true',
        'web': 'false',
        'servo': 'false',
        'servo_i2c_bus': '5',
        'servo_i2c_address': '64',
        'servo_channel': '0',
        'port': '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0',
        'imu_port': '/dev/serial/by-id/usb-Silicon_Labs_HandsFree_IMU_USB_to_UART_Bridge_Controller_0001-if00-port0',
        'lidar_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_f0cee5ac365aee1196638ddc8ffcc75d-if00-port0',
        'rear_half_angle_deg': '74.0',
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in names.items()],
        IncludeLaunchDescription(
            launch('rover_wheel_controller', 'controller.launch.py'),
            launch_arguments={'port': arg('port')}.items(),
            condition=IfCondition(arg('base'))),
        IncludeLaunchDescription(
            launch('rover_lidar', 'lidar_processing.launch.py'),
            launch_arguments={'lidar_port': arg('lidar_port'),
                              'rear_half_angle_deg': arg('rear_half_angle_deg')}.items(),
            condition=IfCondition(arg('lidar'))),
        Node(package='rover_imu', executable='mpu6050_node', name='rover_imu', output='screen',
             parameters=[{'source': 'hfi_b9', 'port': arg('imu_port'),
                          'bus': '/dev/i2c-1', 'address': ParameterValue(104, value_type=int)}],
             condition=IfCondition(arg('imu'))),
        IncludeLaunchDescription(
            launch('rover_description', 'description.launch.py')),
        IncludeLaunchDescription(
            launch('rover_state_estimation', 'ekf.launch.py')),
        IncludeLaunchDescription(
            launch('rover_web', 'web.launch.py'),
            condition=IfCondition(arg('web'))),
        IncludeLaunchDescription(
            launch('servo_pca9685', 'servo.launch.py'),
            launch_arguments={
                'i2c_bus': arg('servo_i2c_bus'),
                'i2c_address': arg('servo_i2c_address'),
                'channel': arg('servo_channel'),
            }.items(),
            condition=IfCondition(arg('servo'))),
    ])
