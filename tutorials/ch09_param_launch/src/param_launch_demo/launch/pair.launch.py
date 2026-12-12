"""하트비트 + 감시 노드 한 쌍. 다른 launch에서 include해서 쓴다."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_name = LaunchConfiguration('robot_name')
    rate_hz = LaunchConfiguration('rate_hz')
    params_file = LaunchConfiguration('params_file')

    heartbeat = Node(
        package='param_launch_demo',
        executable='heartbeat',
        name=LaunchConfiguration('node_name'),
        parameters=[
            params_file,                                    # 1) YAML 파일
            {'robot_name': robot_name,                      # 2) launch 인자로 정하는 값
             'rate_hz': ParameterValue(rate_hz, value_type=float)},
        ],
        output='screen',
    )
    monitor = Node(
        package='param_launch_demo',
        executable='monitor',
        parameters=[params_file],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_monitor')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot'),
        DeclareLaunchArgument('rate_hz', default_value='2.0', description='하트비트 주기(Hz)'),
        DeclareLaunchArgument('use_monitor', default_value='true'),
        DeclareLaunchArgument('node_name', default_value='heartbeat'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('param_launch_demo'), 'config', 'params.yaml'])),
        heartbeat,
        monitor,    # 시작 순서는 보장되지 않는다. monitor는 하트비트가 아직 없어도 동작한다
    ])
