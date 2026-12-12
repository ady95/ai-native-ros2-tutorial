"""mock 하드웨어 2관절 팔: ros2_control_node + robot_state_publisher + 제어기 spawner.

forward_position_controller는 활성, joint_trajectory_controller는 비활성(--inactive)으로 올린다.
"""
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('control_basics')
    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([share, 'urdf', 'mock_arm.urdf.xacro'])]), value_type=str)
    controllers = PathJoinSubstitution([share, 'config', 'mock_arm_controllers.yaml'])

    def spawner(name, *extra):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager', *extra])

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        # Jazzy의 ros2_control_node는 robot_description을 토픽으로 받는다
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers], output='screen'),
        spawner('joint_state_broadcaster'),
        spawner('forward_position_controller'),
        spawner('joint_trajectory_controller', '--inactive'),
    ])
