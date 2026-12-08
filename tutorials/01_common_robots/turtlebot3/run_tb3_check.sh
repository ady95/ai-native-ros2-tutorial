#!/usr/bin/env bash
# TurtleBot3 Gazebo 점검을 N회 반복한다. 결과: results/tb3_<i>.json
# 사용법: ./run_tb3_check.sh [반복 횟수, 기본 1]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle_pi}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-80}"
export GZ_PARTITION="${GZ_PARTITION:-tb3_check}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
WORLD="${WORLD:-turtlebot3_world}"

mkdir -p results
N="${1:-1}"
for i in $(seq 1 "$N"); do
  setsid ros2 launch ./tb3_headless.launch.py world:="$WORLD" > "results/tb3_launch_$i.log" 2>&1 &
  PG=$!
  timeout 180 python3 tb3_check.py > "results/tb3_$i.json" 2> "results/tb3_check_$i.err"
  echo "run $i: exit=$?"
  for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
done
