"""46장 이동 로봇 쪽: 이미 떠 있는 작업장 월드에 TurtleBot3 Waffle Pi를 넣고 Nav2를 띄운다 (ROS_DOMAIN_ID 47).

로봇팔과 이동 로봇은 둘 다 base_link라는 TF 이름을 쓴다. 한 ROS 도메인에 두면 TF 트리가 깨지므로
로봇마다 도메인을 나눴다. Gazebo는 하나이고(GZ_PARTITION 같음), ROS 쪽만 갈라진다.
속도 명령은 /cmd_vel이 아니라 /cmd_vel_safe에서 Gazebo로 간다. 둘 사이는 안전 감시(cell_guard.py)가 잇는다.
사용법: ROS_DOMAIN_ID=47 TURTLEBOT3_MODEL=waffle_pi ros2 launch ./mobile46.launch.py
"""
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
TB3 = get_package_share_directory('turtlebot3_gazebo')
TB3_NAV = get_package_share_directory('turtlebot3_navigation2')
DOCK = (0.45, 0.55, math.pi / 2)            # cell.py의 DOCK과 같다

BRIDGE = [  # (ROS 토픽, gz 토픽, ROS 형식, gz 형식, 방향)
    ('clock', 'clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS'),
    ('joint_states', 'joint_states', 'sensor_msgs/msg/JointState', 'gz.msgs.Model', 'GZ_TO_ROS'),
    ('odom', 'odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
    ('tf', 'tf', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V', 'GZ_TO_ROS'),
    ('imu', 'imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU', 'GZ_TO_ROS'),
    ('scan', 'scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
    ('cmd_vel_safe', 'cmd_vel', 'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ'),
]


def nav2_params():
    """TurtleBot3 공식 Nav2 설정에서 몇 군데만 바꾼 사본을 만든다."""
    with open(os.path.join(TB3_NAV, 'param', 'waffle_pi.yaml'), encoding='utf-8') as f:
        p = yaml.safe_load(f)
    amcl = p['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': DOCK[0], 'y': DOCK[1], 'z': 0.0, 'yaw': DOCK[2]}
    # TurtleBot3 기본값은 잡음이 큰 실제 LiDAR용이다(sigma_hit 0.2, 빔 60개, 25 cm마다 갱신).
    # 시뮬레이터 LiDAR(잡음 1 cm)에 맞게 좁히고 자주 갱신하게 했다. 상하차 위치 오차 5~10 cm → 46-2
    amcl.update({'sigma_hit': 0.05, 'z_hit': 0.9, 'z_rand': 0.05, 'max_beams': 180,
                 'update_min_d': 0.05, 'update_min_a': 0.05})
    p['map_server']['ros__parameters']['yaml_filename'] = os.path.join(HERE, 'map', 'cell46.yaml')
    # 상하차 위치에 정확히 서야 팔이 윗판에 놓을 수 있다: 목표 허용 오차 0.25 m → 0.08 m
    gc = p['controller_server']['ros__parameters']['general_goal_checker'] \
        if 'general_goal_checker' in p['controller_server']['ros__parameters'] \
        else p['controller_server']['ros__parameters']['goal_checker']
    gc['xy_goal_tolerance'], gc['yaw_goal_tolerance'] = 0.08, 0.10
    # 금지 구역(로봇팔 작업 영역, 구역 C)은 지도에 그리지 않고 keepout 필터로 막는다
    for cm in ('local_costmap', 'global_costmap'):
        rp = p[cm][cm]['ros__parameters']
        rp['filters'] = ['keepout_filter']
        rp['keepout_filter'] = {'plugin': 'nav2_costmap_2d::KeepoutFilter', 'enabled': True,
                                'filter_info_topic': '/costmap_filter_info'}
    p['filter_mask_server'] = {'ros__parameters': {
        'use_sim_time': True, 'frame_id': 'map', 'topic_name': '/keepout_filter_mask',
        'yaml_filename': os.path.join(HERE, 'map', 'keepout46.yaml')}}
    p['costmap_filter_info_server'] = {'ros__parameters': {
        'use_sim_time': True, 'type': 0, 'filter_info_topic': '/costmap_filter_info',
        'mask_topic': '/keepout_filter_mask', 'base': 0.0, 'multiplier': 1.0}}
    out = os.path.join(tempfile.gettempdir(), f'nav2_cell46_{os.getpid()}.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(p, f)
    return out


TRAY = """
    <link name="tray">
      <pose>-0.064 0 0.200 0 0 0</pose>
      <inertial><mass>0.1</mass>
        <inertia><ixx>0.0006</ixx><iyy>0.0006</iyy><izz>0.0011</izz></inertia></inertial>
      <collision name="collision"><geometry><box><size>0.26 0.26 0.006</size></box></geometry>
      </collision>
      <visual name="visual"><geometry><box><size>0.26 0.26 0.006</size></box></geometry>
        <material><ambient>0.85 0.1 0.85 1</ambient><diffuse>0.85 0.1 0.85 1</diffuse></material>
      </visual>
    </link>
    <joint name="tray_joint" type="fixed"><parent>base_link</parent><child>tray</child></joint>
"""


def tb3_with_tray():
    """공식 Waffle Pi 모델에 적재판(LiDAR 위 0.2 m, 26 cm 정사각형)을 더한 사본을 만든다.

    원래 윗판에 상자를 올리면 LiDAR 스캔 높이에 걸려 시야를 가린다. 받침 기둥은 LiDAR에 보이므로 생략했다.
    판은 자홍색이다. 팔의 손목 카메라가 이 색으로 적재판을 찾아 놓을 자리를 맞춘다(46-2).
    """
    with open(os.path.join(TB3, 'models', 'turtlebot3_waffle_pi', 'model.sdf'),
              encoding='utf-8') as f:
        sdf = f.read()
    sdf = sdf.replace('<joint name="base_joint"', TRAY + '    <joint name="base_joint"', 1)
    out = os.path.join(tempfile.gettempdir(), f'tb3_tray_{os.getpid()}.sdf')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(sdf)
    return out


def bridge_config():
    out = os.path.join(tempfile.gettempdir(), f'bridge_cell46_{os.getpid()}.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump([{'ros_topic_name': r, 'gz_topic_name': g, 'ros_type_name': rt,
                         'gz_type_name': gt, 'direction': d} for r, g, rt, gt, d in BRIDGE], f)
    return out


def _setup(context):
    params = nav2_params()
    return [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'cell46', '-name', 'turtlebot3',
                        '-file', tb3_with_tray(),
                        '-x', str(DOCK[0]), '-y', str(DOCK[1]), '-z', '0.01', '-Y', str(DOCK[2])]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['--ros-args', '-p', f'config_file:={bridge_config()}']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(TB3, 'launch',
                                                       'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
            launch_arguments={'use_sim_time': 'True',
                              'map': os.path.join(HERE, 'map', 'cell46.yaml'),
                              'params_file': params}.items()),
        # keepout 마스크를 내보내는 지도 서버와 필터 정보 서버(Nav2 costmap filter)
        Node(package='nav2_map_server', executable='map_server', name='filter_mask_server',
             parameters=[params], output='screen'),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', parameters=[params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_costmap_filters', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['filter_mask_server', 'costmap_filter_info_server']}]),
    ]


def generate_launch_description():
    os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle_pi')
    return LaunchDescription([OpaqueFunction(function=_setup)])
