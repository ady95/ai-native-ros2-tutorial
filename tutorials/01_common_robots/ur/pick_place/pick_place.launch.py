"""UR + 흡착 그리퍼 + 물체 월드를 화면 없이 띄운다 (Gazebo + MoveIt 2).

사용법: ros2 launch ./pick_place.launch.py [ur_type:=ur5e] [gui:=false]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    ur_type = LaunchConfiguration('ur_type')
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        DeclareLaunchArgument('gui', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
            launch_arguments={
                'ur_type': ur_type, 'gazebo_gui': gui, 'launch_rviz': 'false',
                'description_file': os.path.join(HERE, 'ur_suction.urdf.xacro'),
                'world_file': os.path.join(HERE, 'pick_place.sdf'),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
            launch_arguments={'ur_type': ur_type, 'use_sim_time': 'true',
                              'launch_rviz': 'false'}.items()),
        # 흡착 명령(ROS→Gazebo)과 물체 실제 위치(Gazebo→ROS, 월드의 OdometryPublisher)
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/gripper/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                        '/gripper/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                        '/pick_box/pose@nav_msgs/msg/Odometry[gz.msgs.Odometry']),
    ])
