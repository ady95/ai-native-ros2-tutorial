"""
31장 깊이 카메라 월드를 띄운다. localize:=true면 색 인식과 3D 위치 노드까지 함께 띄운다.

ros2 launch depth_basics depth_world.launch.py [localize:=true] [object_radius:=0.05]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = get_package_share_directory('depth_basics')
ROS_GZ_SIM = get_package_share_directory('ros_gz_sim')


def generate_launch_description():
    localize = LaunchConfiguration('localize')
    return LaunchDescription([
        DeclareLaunchArgument('localize', default_value='false'),
        DeclareLaunchArgument('object_radius', default_value='0.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ROS_GZ_SIM, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': '-s -r --headless-rendering -v 2 '
                           + os.path.join(PKG, 'worlds', 'depth_world.sdf'),
                'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(PKG, 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
        # 월드의 카메라 자세(높이 0.9 m, 0.7 rad 아래)와 같게
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.9', '--pitch', '0.7',
                        '--frame-id', 'world', '--child-frame-id', 'camera_link']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963',
                        '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame']),
        # 30장의 색 인식 노드를 컬러 영상에 붙인다
        Node(package='vision_basics', executable='color_detector', condition=IfCondition(localize),
             remappings=[('image', '/rgbd_camera/image')],
             parameters=[{'labels': ['red', 'green', 'blue'], 'use_sim_time': True}]),
        Node(package='depth_basics', executable='object_localizer',
             condition=IfCondition(localize),
             remappings=[('depth_image', '/rgbd_camera/depth_image'),
                         ('camera_info', '/rgbd_camera/camera_info')],
             parameters=[{'object_radius': LaunchConfiguration('object_radius'),
                          'use_sim_time': True}]),
    ])
