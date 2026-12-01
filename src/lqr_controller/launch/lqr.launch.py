# launch/lqr.launch.py : contrôleur LQR (remplace le PID, même interface)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('lqr_controller'), 'config', 'lqr_params.yaml')
    return LaunchDescription([
        Node(
            package='lqr_controller',
            executable='lqr_controller_node',
            name='drone_controller',
            output='screen',
            parameters=[params],
        ),
    ])
