"""로봇 두 대분의 노드 쌍을 네임스페이스로 나눠 띄운다."""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def robot(ns, rate):
    pair = PathJoinSubstitution(
        [FindPackageShare('param_launch_demo'), 'launch', 'pair.launch.py'])
    return GroupAction([
        PushRosNamespace(ns),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(pair),
            launch_arguments={
                'robot_name': ns,
                'rate_hz': rate,
                'use_monitor': LaunchConfiguration('use_monitor'),
            }.items(),
        ),
    ])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_monitor', default_value='true'),
        # 이 launch가 띄우는 모든 프로세스에 적용된다
        SetEnvironmentVariable(
            'RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity}] [{name}]: {message}'),
        robot('robot1', '2.0'),
        robot('robot2', '5.0'),
    ])
