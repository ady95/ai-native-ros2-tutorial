"""UR + 흡착 그리퍼 + 물체 월드를 화면 없이 띄운다 (Gazebo + MoveIt 2).

사용법: ros2 launch ./pick_place.launch.py [vision:=true] [ur_type:=ur5e] [gui:=false]
  vision:=true  천장 카메라가 있는 월드(pick_place_vision.sdf)와 카메라 브리지·TF를 함께 띄운다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))


def _setup(context):
    ur_type = LaunchConfiguration('ur_type')
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    vision = LaunchConfiguration('vision').perform(context).lower() == 'true'
    world = os.path.join(HERE, 'pick_place_vision.sdf' if vision else 'pick_place.sdf')
    # ur_sim_control.launch.py는 gz_args를 " -s -r -v 4 " + world_file 로 만든다.
    # 화면 없는 서버에서 카메라를 렌더링하려면 --headless-rendering 이 필요해 world_file 앞에 붙인다.
    world_arg = world if (gui or not vision) else '--headless-rendering ' + world
    bridges = ['/gripper/attach@std_msgs/msg/Empty]gz.msgs.Empty',
               '/gripper/detach@std_msgs/msg/Empty]gz.msgs.Empty',
               '/pick_box/pose@nav_msgs/msg/Odometry[gz.msgs.Odometry']
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
            launch_arguments={
                'ur_type': ur_type, 'gazebo_gui': str(gui).lower(), 'launch_rviz': 'false',
                'description_file': os.path.join(HERE, 'ur_suction.urdf.xacro'),
                'world_file': world_arg,
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
            launch_arguments={'ur_type': ur_type, 'use_sim_time': 'true',
                              'launch_rviz': 'false'}.items()),
    ]
    if vision:
        bridges += ['/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                    '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
        # 카메라 위치(월드 파일과 같은 값)와 광학 좌표계(z 앞, x 오른쪽, y 아래)
        actions += [
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--x', '0.45', '--y', '0', '--z', '1.2', '--pitch', '1.5708',
                            '--frame-id', 'world', '--child-frame-id', 'overhead_camera_link']),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--roll', '-1.5708', '--yaw', '-1.5708',
                            '--frame-id', 'overhead_camera_link',
                            '--child-frame-id', 'overhead_camera_optical']),
        ]
    # 흡착 명령(ROS→Gazebo), 물체 실제 위치(Gazebo→ROS, 상자 모델의 OdometryPublisher), 카메라
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                        arguments=bridges))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('vision', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
