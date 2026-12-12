#!/usr/bin/env bash
# TurtleBot3 + Nav2를 띄우고 순찰 임무를 실행한다.
# 사용법: ./run_patrol.sh [경로 파일, 기본 patrol.yaml] [바퀴 수, 기본 2]
#   BT=default  Nav2 기본 Behavior Tree 사용 (기본값: 이 패키지의 patrol_nav.xml)
# 결과: results/patrol<RUN>.json
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-25}" GZ_PARTITION="${GZ_PARTITION:-ch25_$$}" GZ_IP=127.0.0.1
SHARE="$(ros2 pkg prefix patrol_mission)/share/patrol_mission"
ROUTE="${1:-$SHARE/config/patrol.yaml}"; ROUNDS="${2:-2}"
BT_XML="$SHARE/behavior_trees/patrol_nav.xml"; [ "${BT:-}" = default ] && BT_XML=""
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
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

setsid ros2 launch ../01_common_robots/turtlebot3/tb3_headless.launch.py > "results/sim$TAG.log" 2>&1 &
PGS+=($!)
sleep 8
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
  map:="$TB3_NAV/map/map.yaml" params_file:="$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" \
  > "results/nav$TAG.log" 2>&1 &
PGS+=($!)

# 빈 값으로 -p behavior_tree:= 를 주면 rcl이 인자 해석에 실패하므로, 값이 있을 때만 넘긴다
EXTRA=(); [ -n "$BT_XML" ] && EXTRA=(-p behavior_tree:="$BT_XML")
timeout 1800 ros2 run patrol_mission patrol --ros-args -p use_sim_time:=true \
  -p route_file:="$ROUTE" -p rounds:="$ROUNDS" "${EXTRA[@]}" \
  > "results/patrol$TAG.json" 2> "results/patrol$TAG.err"
echo "patrol: exit=$?"
cat "results/patrol$TAG.json"
