# launch/ts.launch.py : contrôleur Takagi-Sugeno (même interface que PID / LQR / MPC + mode acro)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('ts_controller'), 'config', 'ts_params.yaml')
    return LaunchDescription([
        Node(package='ts_controller', executable='ts_controller_node', name='drone_controller',
             output='screen', parameters=[params]),
    ])
