#!/usr/bin/env bash
# 31-2: 깊이 카메라 월드를 띄우고 3D 위치 추정 정확도를 잰다. 결과: results/accuracy_r<반지름>.json
# 사용법: ./run_accuracy.sh [object_radius=0.0] [trials=10]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ../ch30_vision/install/setup.bash   # 30장 색 인식 노드(밑바탕 작업 공간)
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-31}"
export GZ_PARTITION="${GZ_PARTITION:-depth_world}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
R="${1:-0.0}"
N="${2:-10}"
mkdir -p results

setsid ros2 launch depth_basics depth_world.launch.py localize:=true object_radius:="$R" \
  > results/sim_r$R.log 2>&1 &
SIM_PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$SIM_PG 2>/dev/null; sleep 2; done' EXIT

# 카메라 토픽이 나올 때까지 기다린다
timeout 60 bash -c 'until ros2 topic echo --once /rgbd_camera/camera_info --field width \
  >/dev/null 2>&1; do sleep 0.5; done'
python3 measure_accuracy.py --trials "$N" --seed 1 > results/accuracy_r$R.json
python3 -c "import json; print(json.dumps(json.load(open('results/accuracy_r$R.json'))['summary']))"
