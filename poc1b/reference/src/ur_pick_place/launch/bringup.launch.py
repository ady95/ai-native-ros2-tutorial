"""UR5e + 흡착 그리퍼 Gazebo(Headless) + MoveIt 2 + pick_place_node.

ros2 launch ur_pick_place bringup.launch.py box_x:=0.45 box_y:=-0.25 place_x:=0.45 place_y:=0.25
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {'box_x': '0.45', 'box_y': '-0.25', 'place_x': '0.45', 'place_y': '0.25'}


def _setup(context):
    share = get_package_share_directory('ur_pick_place')
    v = {k: float(LaunchConfiguration(k).perform(context)) for k in ARGS}
    # 상자 위치가 인자로 바뀌므로 월드 파일을 실행할 때 만든다
    world = open(os.path.join(share, 'worlds', 'pick_world.sdf.in'), encoding='utf-8').read()
    for k, val in v.items():
        world = world.replace('{' + k + '}', repr(val))
    fd, world_path = tempfile.mkstemp(prefix='pick_world_', suffix='.sdf')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        f.write(world)

    def include(pkg, name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory(pkg), 'launch', name)),
            launch_arguments=args.items())

    return [
        # 공식 ur_sim_moveit.launch.py는 RViz를 띄우므로 시뮬레이션과 MoveIt을 따로 부른다
        include('ur_simulation_gz', 'ur_sim_control.launch.py',
                ur_type='ur5e', gazebo_gui='false', launch_rviz='false',
                description_file=os.path.join(share, 'urdf', 'ur_suction.urdf.xacro'),
                world_file=world_path),
        include('ur_moveit_config', 'ur_moveit.launch.py',
                ur_type='ur5e', use_sim_time='true', launch_rviz='false'),
        # 흡착 명령(ROS → Gazebo DetachableJoint)
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/gripper/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                        '/gripper/detach@std_msgs/msg/Empty]gz.msgs.Empty']),
        Node(package='ur_pick_place', executable='pick_place_node', output='screen',
             parameters=[{'use_sim_time': True,
                          'box_xy': [v['box_x'], v['box_y']],
                          'place_xy': [v['place_x'], v['place_y']]}]),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d) for k, d in ARGS.items()]
        + [OpaqueFunction(function=_setup)])
