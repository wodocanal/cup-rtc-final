from pathlib import Path
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def publish_model(_context):
    share = Path(get_package_share_directory('rover_description'))
    model = xacro.process_file(str(share / 'urdf/frob.urdf.xacro'), mappings={
        'laser_xyz': '0.162 0 0.039', 'laser_rpy': '3.14159265359 0 3.14159265359',
        'imu_xyz': '0 0 0', 'imu_rpy': '0 0 0'})
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(model.toxml(), value_type=str)}])]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=publish_model)])
