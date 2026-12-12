#!/usr/bin/env bash
# 18-2: mock 하드웨어 2관절 팔을 띄우고 ros2 control 명령을 차례로 실행한다. 시뮬레이터 없음.
# 사용법: ./run_mock_arm.sh
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-72}"

setsid ros2 launch control_basics mock_arm.launch.py > /tmp/mock_arm_$$.log 2>&1 &
PG=$!
trap 'kill -INT -- -$PG 2>/dev/null; sleep 2; kill -KILL -- -$PG 2>/dev/null; rm -f /tmp/mock_arm_$$.log' EXIT
sleep 6

echo "== list_hardware_components"; ros2 control list_hardware_components
echo "== list_hardware_interfaces"; ros2 control list_hardware_interfaces
echo "== list_controllers"; ros2 control list_controllers

echo "== forward_position_controller에 [0.8, -0.4] 명령"
ros2 topic pub --once /forward_position_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.8, -0.4]}" > /dev/null
sleep 1
ros2 topic echo --once /joint_states sensor_msgs/msg/JointState --field position

echo "== 제어기 교체: forward_position → joint_trajectory"
ros2 control switch_controllers --deactivate forward_position_controller \
  --activate joint_trajectory_controller
ros2 control list_controllers
echo "== 비활성 제어기에 명령: 관절이 움직이지 않아야 한다"
ros2 topic pub --once /forward_position_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0]}" > /dev/null
sleep 1
ros2 topic echo --once /joint_states sensor_msgs/msg/JointState --field position
