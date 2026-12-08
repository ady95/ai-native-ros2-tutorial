#!/usr/bin/env bash
# UR(Gazebo, Headless) + MoveIt 2 기준 시나리오를 N회 반복한다. 결과: results/ur_<i>.json
# 사용법: ./run_ur_check.sh [반복 횟수, 기본 1]   UR_TYPE=ur3e ./run_ur_check.sh
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-82}"
export GZ_PARTITION="${GZ_PARTITION:-ur_check}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
UR_TYPE="${UR_TYPE:-ur5e}"

mkdir -p results
N="${1:-1}"
for i in $(seq 1 "$N"); do
  setsid ros2 launch ./ur_headless.launch.py ur_type:="$UR_TYPE" > "results/ur_launch_$i.log" 2>&1 &
  PG=$!
  timeout 300 python3 ../../00_env_check/stage2/moveit_check.py --robot ur \
    > "results/ur_$i.json" 2> "results/ur_check_$i.err"
  echo "run $i: exit=$?"
  for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
done
