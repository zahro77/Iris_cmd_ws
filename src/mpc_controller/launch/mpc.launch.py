# launch/mpc.launch.py : contrôleur MPC (remplace le PID ou le LQR, même interface)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('mpc_controller'), 'config', 'mpc_params.yaml')
    return LaunchDescription([
        Node(
            package='mpc_controller',
            executable='mpc_controller_node',
            name='drone_controller',
            output='screen',
            parameters=[params],
        ),
    ])
