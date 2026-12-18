from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='logistics_mission',
            executable='mission_node',
            output='screen',
            arguments=['--ros-args', '-p', 'use_sim_time:=true'],
        ),
    ])
