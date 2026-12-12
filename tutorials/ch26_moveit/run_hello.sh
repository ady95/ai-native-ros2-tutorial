#!/usr/bin/env bash
# UR(Gazebo, 화면 없음) + MoveIt 2를 띄우고 hello_move_group을 N회 실행한다.
# 결과: results/hello_<i>.txt, launch 로그는 results/launch_<i>.log
# 사용법: ./run_hello.sh [반복 횟수, 기본 1] [--no-wait]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}"
export GZ_PARTITION="${GZ_PARTITION:-ch26}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
LAUNCH=../01_common_robots/ur/ur_headless.launch.py

mkdir -p results
N="${1:-1}"
for i in $(seq 1 "$N"); do
  setsid ros2 launch "$LAUNCH" > "results/launch_$i.log" 2>&1 &
  PG=$!
  timeout 300 ros2 run moveit_basics hello_move_group "${@:2}" > "results/hello_$i.txt" 2>&1
  echo "run $i: exit=$?"
  for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
done
