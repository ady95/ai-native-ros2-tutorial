"""환경 점검용 시뮬레이션 실행.

ros2 launch env_check_bot sim.launch.py headless:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _gz_sim(context):
    pkg = get_package_share_directory('env_check_bot')
    world = os.path.join(pkg, 'worlds', 'env_check.sdf')
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    # -r: 바로 실행, -s: 서버만(GUI 없음), --headless-rendering: 디스플레이 없이 센서 렌더링
    gz_args = f'-r -s --headless-rendering -v 2 {world}' if headless else f'-r -v 2 {world}'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )]


def generate_launch_description():
    pkg = get_package_share_directory('env_check_bot')
    xacro_file = os.path.join(pkg, 'urdf', 'env_check_bot.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'env_check_bot', '-z', '0.01'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                     'use_sim_time': True}],
        output='screen',
    )

    spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            # --param-file: Lyrical 조합에서는 gz_ros2_control의 <parameters>가 제어기 노드로 전달되지 않았다(부록 B)
            arguments=[name, '--controller-manager-timeout', '60',
                       '--param-file', os.path.join(pkg, 'config', 'controllers.yaml')],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )
        for name in ('joint_state_broadcaster', 'diff_drive_controller')
    ]

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true',
                              description='true면 GUI 없이 서버만 실행'),
        OpaqueFunction(function=_gz_sim),
        robot_state_publisher,
        spawn,
        bridge,
        *spawners,
    ])
