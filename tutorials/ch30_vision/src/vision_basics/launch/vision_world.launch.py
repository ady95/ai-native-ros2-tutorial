"""
30장 인식 실습 월드를 화면 없이 띄우고 카메라 토픽과 TF를 준비한다.

ros2 launch vision_basics vision_world.launch.py [gui:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = get_package_share_directory('vision_basics')
ROS_GZ_SIM = get_package_share_directory('ros_gz_sim')


def _gazebo(context):
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    flags = '-r -v 2 ' if gui else '-s -r --headless-rendering -v 2 '
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ROS_GZ_SIM, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': flags + os.path.join(PKG, 'worlds', 'vision_world.sdf'),
                          'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=_gazebo),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(PKG, 'config', 'bridge.yaml'),
                          'use_sim_time': True}],
             output='screen'),
        # 월드의 카메라 받침대 자세(높이 1.2 m, 0.25 rad 아래)와 같게 맞춘다
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '1.2', '--pitch', '0.25',
                        '--frame-id', 'world', '--child-frame-id', 'camera_link']),
        # 몸체(x 앞, z 위) → 광학 좌표계(z 앞, x 오른쪽, y 아래)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963',
                        '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame']),
    ])
