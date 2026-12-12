#!/usr/bin/env bash
# TurtleBot3(빈 월드)로 주행 패턴을 돌며 오도메트리를 Gazebo 참값과 비교한다.
# 사용법: ./run_odom_accuracy.sh <line|spin|square> [반복 횟수] [wheel_odom 추가 인자...]
#   예: ./run_odom_accuracy.sh square 3
#       ./run_odom_accuracy.sh line 1 -p wheel_radius:=0.034    # 반지름 보정 오차 재현
# 결과: results/<패턴>_<반복>.json, 로그는 results/*.log
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}" GZ_PARTITION="${GZ_PARTITION:-ch21_$$}" GZ_IP=127.0.0.1
PATTERN="${1:-square}"; REPEAT="${2:-1}"; shift $(( $# < 2 ? $# : 2 ))
TB3=../01_common_robots/turtlebot3/tb3_headless.launch.py
TAG="${PATTERN}_${REPEAT}${RUN:+_$RUN}"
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

setsid ros2 launch "$TB3" world:=empty_world x_pose:=0.0 y_pose:=0.0 > "results/${TAG}_sim.log" 2>&1 &
PGS+=($!)
# Gazebo가 아는 로봇의 실제 위치(참값)를 /ground_truth로 가져온다
setsid ros2 run ros_gz_bridge parameter_bridge \
  '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
  --ros-args -r /world/default/dynamic_pose/info:=/ground_truth > "results/${TAG}_gt.log" 2>&1 &
PGS+=($!)
setsid ros2 run odom_lab wheel_odom --ros-args -p use_sim_time:=true "$@" \
  > "results/${TAG}_wheel.log" 2>&1 &
PGS+=($!)

timeout 300 ros2 run odom_lab odom_accuracy --ros-args -p use_sim_time:=true \
  -p pattern:="$PATTERN" -p repeat:="$REPEAT" > "results/${TAG}.json" 2> "results/${TAG}.err"
echo "$TAG: exit=$?"; cat "results/${TAG}.json"
