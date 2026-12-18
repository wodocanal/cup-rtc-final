from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SHARE = Path(get_package_share_directory('frob_bringup'))
SERIAL = '/dev/serial/by-id/usb-'
DEFAULTS = {
    'base': 'true', 'web': 'false', 'imu': 'true', 'lidar': 'true',
    'port': SERIAL + 'FTDI_FT232R_USB_UART_A50285BI-if00-port0',
    'imu_source': 'hfi_b9', 'imu_bus': '/dev/i2c-1', 'imu_address': '104',
    'imu_port': SERIAL + 'Silicon_Labs_HandsFree_IMU_USB_to_UART_Bridge_Controller_0001-if00-port0',
    'lidar_port': SERIAL + 'Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_f0cee5ac365aee1196638ddc8ffcc75d-if00-port0',
    'rear_half_angle_deg': '74.0',
}
for sensor, pose in [('laser', (0.162, 0, 0.039, 3.14159265359, 0, 3.14159265359)),
                     ('imu', (0, 0, 0, 0, 0, 0))]:
    for axis, value in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), pose):
        DEFAULTS[f'{sensor}_{axis}'] = str(value)


def robot_model(context):
    mappings = {}
    for sensor in ('laser', 'imu'):
        for field, axes in [('xyz', ('x', 'y', 'z')), ('rpy', ('roll', 'pitch', 'yaw'))]:
            mappings[sensor + '_' + field] = ' '.join(
                LaunchConfiguration(sensor + '_' + axis).perform(context) for axis in axes)
    model = xacro.process_file(str(SHARE / 'urdf/frob.urdf.xacro'), mappings=mappings)
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(model.toxml(), value_type=str)}])]


def generate_launch_description():
    arg = LaunchConfiguration
    base = Path(get_package_share_directory('frob_base')) / 'launch/base.launch.py'
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in DEFAULTS.items()],
        OpaqueFunction(function=robot_model),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base)),
            condition=IfCondition(arg('base')), launch_arguments={
                'rviz': 'false', 'port': arg('port'), 'web': arg('web'),
                'publish_tf': 'false', 'odom_topic': '/wheel/odometry',
                'wheel_feedback_topic': '/wheel/odometry'}.items()),
        Node(package='frob_imu', executable='mpu6050_node', name='frob_imu',
             condition=IfCondition(arg('imu')), output='screen',
             parameters=[{'source': arg('imu_source'), 'bus': arg('imu_bus'),
                          'port': arg('imu_port'), 'address': ParameterValue(arg('imu_address'), value_type=int)}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base.with_name('lidar.launch.py'))),
            condition=IfCondition(arg('lidar')), launch_arguments={
                'publish_tf': 'false', 'lidar_port': arg('lidar_port'),
                'rear_half_angle_deg': arg('rear_half_angle_deg'),
                **{axis: arg('laser_' + axis) for axis in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
            }.items()),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(SHARE / 'config/ekf.yaml')],
             remappings=[('odometry/filtered', '/odom')], output='screen'),
    ])
