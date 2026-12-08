"""TurtleBot3 Gazebo(Headless) + Nav2 + patrol_node."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    tb3_gz = get_package_share_directory('turtlebot3_gazebo')
    tb3_nav = get_package_share_directory('turtlebot3_navigation2')
    nav2 = get_package_share_directory('nav2_bringup')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = os.path.join(tb3_gz, 'worlds', 'turtlebot3_world.world')
    default_params = os.path.join(get_package_share_directory('tb3_patrol'), 'config', 'patrol.yaml')

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument('patrol_params', default_value=default_params),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_gz, 'models')),
        # 공식 turtlebot3_world.launch.py는 GUI를 항상 띄우므로 서버만(-s) 직접 띄운다
        include(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py'),
                gz_args=f'-r -s --headless-rendering -v 2 {world}', on_exit_shutdown='true'),
        include(os.path.join(tb3_gz, 'launch', 'robot_state_publisher.launch.py'),
                use_sim_time='true'),
        include(os.path.join(tb3_gz, 'launch', 'spawn_turtlebot3.launch.py'),
                x_pose='-2.0', y_pose='-0.5'),
        # 공식 navigation2.launch.py는 RViz를 띄우고 use_sim_time 기본값이 false라 직접 부른다
        TimerAction(period=5.0, actions=[
            include(os.path.join(nav2, 'launch', 'bringup_launch.py'),
                    use_sim_time='True', map=os.path.join(tb3_nav, 'map', 'map.yaml'),
                    params_file=os.path.join(tb3_nav, 'param', 'waffle_pi.yaml')),
            # name=을 주면 같은 프로세스의 모든 노드(patrol_range 포함) 이름이 바뀌므로 주지 않는다
            Node(package='tb3_patrol', executable='patrol_node', output='screen',
                 parameters=[LaunchConfiguration('patrol_params'), {'use_sim_time': True}]),
        ]),
    ])
