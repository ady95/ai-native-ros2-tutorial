#!/usr/bin/env bash
# UR(Gazebo, 화면 없음) + MoveIt 2를 띄우고 이 폴더의 파이썬 스크립트 하나를 실행한 뒤 정리한다.
# 사전 준비: ../ch26_moveit 에서 colcon build (moveit_basics 패키지를 쓴다)
# 사용법: ./run.sh plan_goals.py --n 10      → results/plan_goals.txt
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ../ch26_moveit/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
export GZ_PARTITION="${GZ_PARTITION:-ch27}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

SCRIPT="$1"; shift
NAME="$(basename "$SCRIPT" .py)"
mkdir -p results
setsid ros2 launch ../01_common_robots/ur/ur_headless.launch.py > "results/${NAME}_launch.log" 2>&1 &
PG=$!
timeout 900 python3 "$SCRIPT" "$@" 2>&1 | tee "results/$NAME.txt"
for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
