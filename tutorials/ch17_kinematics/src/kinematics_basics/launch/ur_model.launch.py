"""UR5e 모델만 띄운다: robot_state_publisher가 /joint_states를 받아 TF를 발행한다(시뮬레이터 없음)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('ur_description'), 'urdf', 'ur.urdf.xacro'])
    description = Command([FindExecutable(name='xacro'), ' ', xacro_file,
                           ' ur_type:=', LaunchConfiguration('ur_type'), ' name:=ur'])
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}]),
    ])
