"""Launch file for the drive_controller node only.

Loads parameters from ``config/drive_params.yaml`` by default.
Override with:
    ros2 launch drive_controller drive_controller.launch.py params_file:=/path/to/custom.yaml
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_dir = get_package_share_directory('drive_controller')
    default_params = os.path.join(pkg_dir, 'config', 'drive_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to the drive controller parameter YAML file',
        ),
        Node(
            package='drive_controller',
            executable='drive_controller',
            name='drive_controller_node',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
    ])
