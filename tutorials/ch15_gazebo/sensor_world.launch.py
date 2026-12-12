"""sensor_world.sdf를 화면 없이 띄우고 ros_gz_bridge로 /clock·/scan·/imu를 ROS 2에 연결한다.

ros2 launch ./sensor_world.launch.py [gui:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ROS_GZ_SIM = get_package_share_directory('ros_gz_sim')


def _gazebo(context):
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    # -s: 서버만, -r: 바로 시작, --headless-rendering: 화면 없이 센서 렌더링
    flags = '-r -v 2 ' if gui else '-s -r --headless-rendering -v 2 '
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ROS_GZ_SIM, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': flags + os.path.join(HERE, 'sensor_world.sdf'),
                          'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=_gazebo),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(HERE, 'bridge.yaml')}],
             output='screen'),
        # 센서 좌표계를 TF에 알린다(받침대 원점 = 센서 위치)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.25', '--frame-id', 'world', '--child-frame-id', 'lidar_link']),
    ])
