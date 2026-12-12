#!/usr/bin/env bash
# Pick-and-Place를 N회 실행하고, 매 회 끝에 독립 관찰자(gz_observer.py)로 상자 위치를 따로 잰다.
# 결과: results/<고장>_<i>.json(로봇·점검 코드 쪽), results/<고장>_<i>_obs.json(독립 관찰)
# 사용법: ./run_observed.sh [반복 횟수, 기본 1] [고장: none | no_suction | offset, 기본 none]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-89}"
export GZ_PARTITION="${GZ_PARTITION:-ch29}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
PP=../01_common_robots/ur/pick_place

mkdir -p results
N="${1:-1}"; FAULT="${2:-none}"
for i in $(seq 1 "$N"); do
  setsid ros2 launch "$PP/pick_place.launch.py" > "results/${FAULT}_${i}_launch.log" 2>&1 &
  PG=$!
  timeout 300 python3 fault_run.py --fault "$FAULT" > "results/${FAULT}_$i.json" 2> "results/${FAULT}_${i}.err"
  echo "run $i ($FAULT): exit=$?"
  python3 gz_observer.py > "results/${FAULT}_${i}_obs.json"
  for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
done
python3 summarize.py results
