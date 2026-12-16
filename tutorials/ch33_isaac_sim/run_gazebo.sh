#!/usr/bin/env bash
# 33-3 비교용: 같은 UR5e를 Gazebo(Headless)로 띄우고 isaac_check.py --gazebo로 같은 점검을 한다.
# 사용법: ./run_gazebo.sh        (19장과 같은 ur_simulation_gz 필요)
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export GZ_PARTITION="${GZ_PARTITION:-ch33}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
T0=$(date +%s.%N)

# 관절 궤적 제어기 대신 위치 제어기를 켠다: Isaac Sim과 같은 "위치 목표를 바로 주는" 방식
setsid ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e \
  gazebo_gui:=false launch_rviz:=false initial_joint_controller:=forward_position_controller \
  > gazebo.log 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
for i in $(seq 1 90); do
  ros2 control list_controllers 2>/dev/null | grep -q "^forward_position_controller.*active" && break
  sleep 1
done
echo "제어기 준비까지 $(awk "BEGIN{printf \"%.1f\", $(date +%s.%N) - $T0}") s"
python3 isaac_check.py --gazebo
