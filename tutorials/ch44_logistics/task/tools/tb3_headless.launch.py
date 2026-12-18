"""TurtleBot3를 화면 없이(Headless) Gazebo에 띄운다.

공식 turtlebot3_world.launch.py는 GUI 클라이언트(gz sim -g)를 항상 함께 띄우고,
on_exit_shutdown이 켜져 있어 화면이 없는 서버에서는 GUI가 실패하는 순간 전체가 종료된다.
여기서는 서버만 띄우고(-s), 카메라·GPU LiDAR 렌더링을 위해 --headless-rendering을 켠다.

사용법:
  export TURTLEBOT3_MODEL=waffle_pi
  ros2 launch ./tb3_headless.launch.py [world:=turtlebot3_world|turtlebot3_house|empty_world] [gui:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

TB3 = get_package_share_directory('turtlebot3_gazebo')
ROS_GZ_SIM = get_package_share_directory('ros_gz_sim')


def _gazebo(context):
    world = os.path.join(TB3, 'worlds', LaunchConfiguration('world').perform(context) + '.world')
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    flags = '-r -v 2 ' if gui else '-r -s --headless-rendering -v 2 '
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ROS_GZ_SIM, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': flags + world, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    launch_dir = os.path.join(TB3, 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='turtlebot3_world'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(TB3, 'models')),
        OpaqueFunction(function=_gazebo),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'spawn_turtlebot3.launch.py')),
            launch_arguments={'x_pose': LaunchConfiguration('x_pose'),
                              'y_pose': LaunchConfiguration('y_pose')}.items()),
    ])
