import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('hello_py'), 'config', 'greeter.yaml')
    return LaunchDescription([
        Node(
            package='hello_py',
            executable='greeter_node',
            parameters=[config],
            output='screen',
        ),
    ])
