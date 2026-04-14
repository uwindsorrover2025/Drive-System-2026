"""Full-stack launch: joy_node + teleop_twist_joy + drive_controller_node.

Launches the complete joystick teleoperation stack for the 6-motor
differential drive system.  Uses PS4 controller mappings by default.

Override config files:
    ros2 launch drive_controller drive_controller_joy.launch.py \
        params_file:=/path/to/drive_params.yaml \
        joy_config:=/path/to/joy_teleop.yaml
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
    default_joy_config = os.path.join(pkg_dir, 'config', 'joy_teleop.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to drive controller parameter YAML',
        ),
        DeclareLaunchArgument(
            'joy_config',
            default_value=default_joy_config,
            description='Path to joy teleop config YAML',
        ),
        DeclareLaunchArgument(
            'joy_dev',
            default_value='/dev/input/js0',
            description='Joystick device path',
        ),

        # Drive controller node
        Node(
            package='drive_controller',
            executable='drive_controller',
            name='drive_controller_node',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),

        # Joy node (reads joystick hardware)
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{
                'device_id': 0,
                'deadzone': 0.05,
                'autorepeat_rate': 20.0,
            }],
            output='screen',
        ),

        # Teleop twist joy (converts Joy → Twist on /cmd_vel)
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[LaunchConfiguration('joy_config')],
            remappings=[('cmd_vel', '/cmd_vel')],
            output='screen',
        ),
    ])
