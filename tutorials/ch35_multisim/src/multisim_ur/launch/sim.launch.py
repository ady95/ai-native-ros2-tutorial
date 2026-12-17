"""
35장: 시뮬레이터만 골라서 UR5e + 공통 제어기를 띄운다.

ros2 launch multisim_ur sim.launch.py sim:=gz       # Gazebo Sim (Headless)
ros2 launch multisim_ur sim.launch.py sim:=mujoco   # MuJoCo (Headless)
ros2 launch multisim_ur sim.launch.py sim:=isaac    # Isaac Sim은 따로 띄워 둔다
ros2 launch multisim_ur sim.launch.py sim:=mock     # 시뮬레이터 없이 (계약 점검용)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

SIMS = ('gz', 'mujoco', 'isaac', 'mock')
DEFAULT_MJCF = '~/work/mujoco_menagerie/universal_robots_ur5e/scene.xml'


def adapter_nodes(sim, controllers, use_sim_time):
    """시뮬레이터마다 다른 부분: 제어기 관리자를 누가 띄우는지."""
    if sim == 'gz':
        gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'),
                                 'launch', 'gz_sim.launch.py')
        return [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                     launch_arguments={'gz_args': '-s -r -v 2 empty.sdf'}.items()),
            Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'ur']),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        ]
    pkg = 'mujoco_ros2_control' if sim == 'mujoco' else 'controller_manager'
    return [Node(package=pkg, executable='ros2_control_node', output='both',
                 parameters=[controllers, {'use_sim_time': use_sim_time}])]


def setup(context):
    sim = LaunchConfiguration('sim').perform(context)
    if sim not in SIMS:
        raise RuntimeError(f'sim은 {SIMS} 중 하나여야 합니다: {sim}')
    share = get_package_share_directory('multisim_ur')
    controllers = os.path.join(share, 'config', 'controllers.yaml')
    mjcf = os.path.expanduser(LaunchConfiguration('mujoco_model').perform(context))
    urdf = xacro.process_file(
        os.path.join(share, 'urdf', 'ur5e_multisim.urdf.xacro'),
        mappings={'sim': sim, 'controllers': controllers, 'mujoco_model': mjcf},
    ).toxml()
    use_sim_time = sim != 'mock'
    description = {'robot_description': ParameterValue(urdf, value_type=str)}

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description, {'use_sim_time': use_sim_time}]),
    ]
    nodes += adapter_nodes(sim, controllers, use_sim_time)
    for name in ('joint_state_broadcaster', 'joint_trajectory_controller'):
        nodes.append(Node(package='controller_manager', executable='spawner',
                          arguments=[name, '--controller-manager-timeout', '180']))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='mock',
                              description='gz | mujoco | isaac | mock'),
        DeclareLaunchArgument('mujoco_model', default_value=DEFAULT_MJCF,
                              description='MuJoCo scene.xml 경로'),
        OpaqueFunction(function=setup),
    ])
