"""정적 변환 + 동적 변환 + 조회를 한 번에 띄운다(로봇·시뮬레이터 없이).

odom ──(정적)── sensor_mount        odom ──(동적, 20 Hz)── orbit_target
frame_watcher가 sensor_mount 기준으로 orbit_target의 위치를 조회한다.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0.5', '--y', '0', '--z', '0.2', '--yaw', '0',
                        '--frame-id', 'odom', '--child-frame-id', 'sensor_mount']),
        Node(package='tf_practice', executable='orbit_broadcaster',
             parameters=[{'parent_frame': 'odom', 'radius': 1.0, 'omega': 0.5}]),
        Node(package='tf_practice', executable='frame_watcher',
             parameters=[{'target_frame': 'sensor_mount', 'source_frame': 'orbit_target'}]),
    ])
