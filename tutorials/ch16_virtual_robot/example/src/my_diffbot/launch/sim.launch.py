import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('my_diffbot')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = os.path.join(pkg, 'worlds', 'my_world.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'my_diffbot.urdf.xacro')
    bridge_config = os.path.join(pkg, 'config', 'bridge.yaml')

    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz_sim_source = PythonLaunchDescriptionSource(
        os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py'))

    # Headless (default): server only, render sensors off-screen, start running.
    gz_headless = IncludeLaunchDescription(
        gz_sim_source,
        launch_arguments={
            'gz_args': ['-s -r --headless-rendering ', world],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=UnlessCondition(gui))

    gz_gui = IncludeLaunchDescription(
        gz_sim_source,
        launch_arguments={
            'gz_args': ['-r ', world],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=IfCondition(gui))

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-world', 'my_world', '-name', 'my_diffbot',
                   '-topic', 'robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.01', '-Y', '0.0'],
        parameters=[{'use_sim_time': True}])

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open the Gazebo GUI (needs a display)'),
        gz_headless,
        gz_gui,
        robot_state_publisher,
        spawn,
        bridge,
    ])
