"""Panda + MoveIt 2 Headless 실행 (RViz 없음, mock_components 하드웨어).

moveit_resources_panda_moveit_config의 demo.launch.py에서 RViz·DB를 뺀 구성이다.
ros2 launch ./panda_headless.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('moveit_resources_panda')
        .robot_description(file_path='config/panda.urdf.xacro',
                           mappings={'ros2_control_hardware_type': 'mock_components'})
        .robot_description_semantic(file_path='config/panda.srdf')
        .planning_scene_monitor(publish_robot_description=True,
                                publish_robot_description_semantic=True)
        .trajectory_execution(file_path='config/gripper_moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    controllers = os.path.join(get_package_share_directory('moveit_resources_panda_moveit_config'),
                               'config', 'ros2_controllers.yaml')

    def spawner(name):
        # --param-file: Lyrical 조합에서는 ros2_control_node의 설정이 제어기 노드로 전달되지 않았다(부록 B)
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '-c', '/controller_manager', '--param-file', controllers])

    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--frame-id', 'world', '--child-frame-id', 'panda_link0']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[moveit_config.robot_description], output='log'),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=[moveit_config.to_dict()], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers],
             remappings=[('/controller_manager/robot_description', '/robot_description')],
             output='screen'),
        spawner('joint_state_broadcaster'),
        spawner('panda_arm_controller'),
        spawner('panda_hand_controller'),
    ])
