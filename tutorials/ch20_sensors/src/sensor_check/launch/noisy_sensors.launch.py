"""노이즈 센서 월드를 화면 없이 띄우고 브리지와 센서 프레임의 정적 TF를 함께 실행한다."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('sensor_check')
    world = os.path.join(share, 'worlds', 'noisy_sensors.sdf')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -s --headless-rendering -v 2 {world}',
                          'on_exit_shutdown': 'true'}.items())
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                               'use_sim_time': True}])
    tfs = [Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=['--z', '0.25', '--frame-id', 'world', '--child-frame-id', frame])
           for frame in ('lidar_link', 'imu_link', 'camera_link')]
    return LaunchDescription([gz, bridge, *tfs])
