#!/usr/bin/env bash
# UR + 흡착 그리퍼 Pick-and-Place를 N회 반복한다. 결과: results/pp_<i>.json, 로그는 회차별로 남긴다.
# 사용법: ./run_pick_place.sh [반복 횟수, 기본 1]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export GZ_PARTITION="${GZ_PARTITION:-pick_place}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

mkdir -p results
N="${1:-1}"
for i in $(seq 1 "$N"); do
  setsid ros2 launch ./pick_place.launch.py > "results/pp_launch_$i.log" 2>&1 &
  PG=$!
  timeout 300 python3 pick_place_check.py > "results/pp_$i.json" 2> "results/pp_check_$i.err"
  echo "run $i: exit=$?"
  for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
done
