"""TurtleBot3(Headless Gazebo) + robot_localization EKF.

ekf_tf:=true(기본)  브리지에서 /tf를 빼고 EKF가 odom → base_footprint를 발행한다.
ekf_tf:=false       공식 브리지를 그대로 쓰고(플러그인이 TF 발행), EKF는 /odometry/filtered만 낸다.
ekf:=false          EKF를 띄우지 않는다(22-3 장애물 실습).
world_file:=<경로>  turtlebot3_gazebo 월드 대신 쓸 월드 파일(예: 이 패키지의 worlds/box_world.sdf).

사용법:
  export TURTLEBOT3_MODEL=waffle_pi
  ros2 launch lidar_fusion tb3_fusion.launch.py [world:=empty_world] [ekf_tf:=true] [ekf:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TB3 = get_package_share_directory('turtlebot3_gazebo')
HERE = get_package_share_directory('lidar_fusion')
IMU_FRAME = 'waffle_pi/imu_link/tb3_imu'   # Gazebo IMU 메시지의 frame_id. TF 트리에 없는 이름이다


def _setup(context):
    world = (LaunchConfiguration('world_file').perform(context)
             or os.path.join(TB3, 'worlds', LaunchConfiguration('world').perform(context) + '.world'))
    ekf_tf = LaunchConfiguration('ekf_tf').perform(context).lower() == 'true'
    use_ekf = LaunchConfiguration('ekf').perform(context).lower() == 'true'
    nodes = []
    if use_ekf:
        nodes.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                          parameters=[os.path.join(HERE, 'config', 'ekf.yaml'),
                                      {'use_sim_time': True, 'publish_tf': ekf_tf}]))
    bridge = (os.path.join(HERE, 'config', 'bridge_no_tf.yaml') if ekf_tf
              else os.path.join(TB3, 'params', 'turtlebot3_waffle_pi_bridge.yaml'))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-r -s --headless-rendering -v 2 ' + world,
                              'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': bridge}]),
    ] + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty_world'),
        DeclareLaunchArgument('ekf_tf', default_value='true'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('world_file', default_value=''),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(TB3, 'models')),
        OpaqueFunction(function=_setup),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(TB3, 'launch', 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'waffle_pi', '-z', '0.01',
                        '-x', LaunchConfiguration('x_pose'), '-y', LaunchConfiguration('y_pose'),
                        '-file', os.path.join(TB3, 'models', 'turtlebot3_waffle_pi', 'model.sdf')]),
        # IMU frame_id를 TF 트리에 잇는다. 없으면 EKF가 IMU 측정을 base_footprint로 변환하지 못해 버린다
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'imu_link', '--child-frame-id', IMU_FRAME],
             parameters=[{'use_sim_time': True}]),
    ])
