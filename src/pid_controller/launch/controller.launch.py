# launch/controller.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('pid_controller')
    params_file = os.path.join(pkg_share, 'config', 'pid_params.yaml')

    controller_node = Node(
        package='pid_controller',
        executable='cascade_controller_node',
        name='drone_controller',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([controller_node])
