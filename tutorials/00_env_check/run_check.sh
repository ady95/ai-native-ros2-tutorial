#!/usr/bin/env bash
# 1단계 환경 점검: Headless Gazebo + ros_gz + gz_ros2_control
# 사용법: ./run_check.sh [반복 횟수, 기본 1]
# 주의: set -u를 쓰면 ROS 2 setup.bash가 AMENT_TRACE_SETUP_FILES unbound 오류로 실패한다
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export GZ_PARTITION="${GZ_PARTITION:-env_check}"
export GZ_IP="${GZ_IP:-127.0.0.1}"   # gz-transport 멀티캐스트 경고(IP_ADD_MEMBERSHIP) 방지

mkdir -p results
N="${1:-1}"
for i in $(seq 1 "$N"); do
  # setsid로 launch를 새 프로세스 그룹으로 띄워, 끝낼 때 이 실행이 띄운 것만 정리한다
  setsid ros2 launch env_check_bot sim.launch.py headless:=true > "results/launch_$i.log" 2>&1 &
  LAUNCH_PID=$!
  timeout 180 ros2 run env_check_bot stage1_check.py --ros-args -p use_sim_time:=true \
    > "results/stage1_$i.json" 2> "results/check_$i.err"
  echo "run $i: exit=$?"
  kill -INT -- -"$LAUNCH_PID" 2>/dev/null
  sleep 5
  kill -TERM -- -"$LAUNCH_PID" 2>/dev/null   # gz sim이 남아 있으면 그룹 전체에 TERM
  sleep 2
  kill -KILL -- -"$LAUNCH_PID" 2>/dev/null
  wait 2>/dev/null
done
