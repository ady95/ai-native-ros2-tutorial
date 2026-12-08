#!/usr/bin/env bash
# 카메라 인식 Pick-and-Place를 시드 1..N으로 반복한다(시드가 같으면 상자 배치가 같다).
# 결과: results/vision_<평면>_<시드>.json, 인식 화면 results/vision_seed<시드>_<평면>.png
# 사용법: ./run_vision.sh [반복 횟수, 기본 1] [시작 시드, 기본 1]
#         PLANE=top ./run_vision.sh 10   (광선 교점 높이를 윗면으로 — 비교용)
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-84}"
export GZ_PARTITION="${GZ_PARTITION:-pick_place_vision}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

mkdir -p results
N="${1:-1}"; S="${2:-1}"; PLANE="${PLANE:-center}"
for seed in $(seq "$S" $((S + N - 1))); do
  setsid ros2 launch ./pick_place.launch.py vision:=true > "results/vision_launch_${PLANE}_$seed.log" 2>&1 &
  PG=$!
  timeout 300 python3 vision_pick_place.py --seed "$seed" --plane "$PLANE" \
    > "results/vision_${PLANE}_$seed.json" 2> "results/vision_check_${PLANE}_$seed.err"
  echo "seed $seed: exit=$?"
  for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
done
