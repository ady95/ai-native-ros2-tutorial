"""UR + Gazebo + MoveIt 2를 화면 없이(Headless) 띄운다.

공식 ur_simulation_gz/ur_sim_moveit.launch.py는 RViz를 항상 켜고(launch_rviz 고정 true)
Gazebo GUI 옵션을 넘겨주지 않아, 화면이 없는 서버에서는 그대로 쓸 수 없다.
여기서는 같은 두 launch 파일을 gazebo_gui:=false, launch_rviz:=false로 직접 부른다.

사용법:
  ros2 launch ./ur_headless.launch.py [ur_type:=ur5e] [gui:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type = LaunchConfiguration('ur_type')
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        DeclareLaunchArgument('gui', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
            launch_arguments={'ur_type': ur_type, 'gazebo_gui': gui,
                              'launch_rviz': 'false'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
            launch_arguments={'ur_type': ur_type, 'use_sim_time': 'true',
                              'launch_rviz': 'false'}.items()),
    ])
