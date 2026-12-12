#!/usr/bin/env bash
# TurtleBot3(Gazebo, Headless) + Nav2를 띄우고 목표 파일의 목표를 차례로 주행한다.
# 사용법: ./run_nav2.sh [목표 파일, 기본 nav_lab의 goals.yaml]
#   MAP=<map.yaml>  다른 지도 사용(예: 23장에서 만든 지도). 기본은 turtlebot3_navigation2의 지도
#   BT=<xml>        NavigateToPose에 쓸 Behavior Tree XML(25장)
# 결과: results/nav2<RUN>.json, 로그 results/*.log
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-24}" GZ_PARTITION="${GZ_PARTITION:-ch24_$$}" GZ_IP=127.0.0.1
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
GOALS="${1:-$(ros2 pkg prefix nav_lab)/share/nav_lab/config/goals.yaml}"
MAP="${MAP:-$TB3_NAV/map/map.yaml}"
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


setsid ros2 launch ../01_common_robots/turtlebot3/tb3_headless.launch.py \
  > "results/sim$TAG.log" 2>&1 &
PGS+=($!)
sleep 8
# 공식 turtlebot3_navigation2 launch는 RViz를 띄우고 use_sim_time 기본값이 false다.
# Headless 시뮬레이션에서는 nav2_bringup을 TurtleBot3 파라미터로 직접 부른다.
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
  map:="$MAP" params_file:="$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" \
  > "results/nav$TAG.log" 2>&1 &
PGS+=($!)

# 빈 값으로 -p behavior_tree:= 를 주면 rcl이 인자 해석에 실패하므로, 값이 있을 때만 넘긴다
EXTRA=(); [ -n "${BT:-}" ] && EXTRA=(-p behavior_tree:="$BT")
timeout 1200 ros2 run nav_lab nav_goals --ros-args -p use_sim_time:=true \
  -p goals_file:="$GOALS" "${EXTRA[@]}" \
  > "results/nav2$TAG.json" 2> "results/nav2$TAG.err"
echo "nav_goals: exit=$?"

cat "results/nav2$TAG.json"
