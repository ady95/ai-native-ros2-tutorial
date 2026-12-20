"""46장 로봇팔 쪽: 작업장 월드(cell46.sdf) + UR5e 흡착 그리퍼 + MoveIt 2 (ROS_DOMAIN_ID 46).

45장 pp45.launch.py와 같은 구성이며 월드만 바꿨다. 흡착 그리퍼 URDF와 판정 노드는 45장 것을 쓴다.
사용법: ROS_DOMAIN_ID=46 ros2 launch ./arm46.launch.py [gui:=false]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))
CH45 = os.path.join(HERE, '..', 'ch45_vision_arm')
COLORS = ('red', 'green', 'blue')


def _setup(context):
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    world = os.path.join(HERE, 'cell46.sdf')
    world_arg = world if gui else '--headless-rendering ' + world
    bridges = ['/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
               '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
               '/wrist_camera/image@sensor_msgs/msg/Image[gz.msgs.Image']
    for c in COLORS:
        bridges += [f'/gripper/attach/box_{c}@std_msgs/msg/Empty]gz.msgs.Empty',
                    f'/gripper/detach/box_{c}@std_msgs/msg/Empty]gz.msgs.Empty',
                    f'/box_{c}/pose@nav_msgs/msg/Odometry[gz.msgs.Odometry']
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
            launch_arguments={
                'ur_type': 'ur5e', 'gazebo_gui': str(gui).lower(), 'launch_rviz': 'false',
                'description_file': os.path.join(CH45, 'ur_suction45.urdf.xacro'),
                'world_file': world_arg,
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
            launch_arguments={'ur_type': 'ur5e', 'use_sim_time': 'true',
                              'launch_rviz': 'false'}.items()),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0.45', '--y', '0', '--z', '1.2', '--pitch', '1.5708',
                        '--frame-id', 'world', '--child-frame-id', 'overhead_camera_link']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--roll', '-1.5708', '--yaw', '-1.5708',
                        '--frame-id', 'overhead_camera_link',
                        '--child-frame-id', 'overhead_camera_optical']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=bridges),
        ExecuteProcess(cmd=['python3', os.path.join(CH45, 'suction.py')], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
