#!/usr/bin/env bash
# TurtleBot3(turtlebot3_world)를 LiDAR 탐색 주행으로 돌리며 SLAM Toolbox로 지도를 만들고 저장한다.
# 사용법: ./run_slam.sh [주행 시간(시뮬레이션 초), 기본 180]
# 결과: results/slam_map<RUN>.{yaml,pgm}, results/wander<RUN>.json, results/quality<RUN>.json
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}" GZ_PARTITION="${GZ_PARTITION:-ch23_$$}" GZ_IP=127.0.0.1
DURATION="${1:-180}"
TB3=../01_common_robots/turtlebot3/tb3_headless.launch.py
TAG="${RUN:+_$RUN}"
mkdir -p results
PGS=()   # 이 스크립트가 띄운 프로세스 그룹. 중간에 끊겨도(Ctrl+C, 파이프 종료) 반드시 정리한다
cleanup() {
  for sig in INT TERM KILL; do
    for pg in "${PGS[@]}"; do kill -"$sig" -- -"$pg" 2>/dev/null; done
    sleep 2
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP PIPE
# 같은 도메인에 이전 실행의 노드가 남아 있으면 토픽이 섞인다(24-4)
if [ -n "$(ros2 node list --no-daemon 2>/dev/null)" ]; then
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 에 실행 중인 노드가 있습니다. 먼저 정리하세요." >&2; exit 1
fi

setsid ros2 launch "$TB3" world:=turtlebot3_world > "results/sim$TAG.log" 2>&1 &
PGS+=($!)
sleep 8
setsid ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true > "results/slam$TAG.log" 2>&1 &
PGS+=($!)
sleep 5

timeout $((DURATION * 2 + 120)) ros2 run map_lab wander --ros-args -p use_sim_time:=true \
  -p duration:="$DURATION" > "results/wander$TAG.json" 2> "results/wander$TAG.err"
echo "wander: exit=$?"
# 지도 저장: /map을 받아 PGM(그림)과 YAML(해상도·원점)로 쓴다.
# 새 노드가 발행자를 발견하는 데 최대 약 3초가 걸리는데 map_saver의 기본 대기는 2초라, 대기 시간을 늘린다
timeout 60 ros2 run nav2_map_server map_saver_cli -f "results/slam_map$TAG" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 > "results/map_saver$TAG.log" 2>&1
echo "map_saver: exit=$?"
ros2 run map_lab map_quality "results/slam_map$TAG.yaml" \
  /opt/ros/jazzy/share/turtlebot3_navigation2/map/map.yaml > "results/quality$TAG.json"

cat "results/wander$TAG.json"; cat "results/quality$TAG.json"
