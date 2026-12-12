#!/usr/bin/env bash
# TurtleBot3(Headless Gazebo) + foxglove_bridge. 서버는 화면 없이 돌리고 다른 PC의 Foxglove 앱으로 본다.
# 사용법: ./run_tb3_foxglove.sh                (Ctrl+C로 종료)
#         FOXGLOVE_PORT=8766 ./run_tb3_foxglove.sh
#         PROBE_ONLY=1 ./run_tb3_foxglove.sh   (채널 목록만 확인하고 종료)
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-66}"
export GZ_PARTITION="${GZ_PARTITION:-tb3_foxglove}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
PORT="${FOXGLOVE_PORT:-8765}"
TB3=../01_common_robots/turtlebot3

# 포트가 이미 쓰이고 있으면 bridge가 시작에 실패한다. 먼저 확인한다.
if ss -ltn | grep -q ":$PORT "; then
  echo "포트 $PORT 이(가) 이미 사용 중입니다. FOXGLOVE_PORT=8766 처럼 다른 포트를 지정하세요." >&2
  exit 1
fi

mkdir -p results
setsid ros2 launch "$TB3/tb3_headless.launch.py" > results/fg_sim.log 2>&1 &
SIM_PG=$!
setsid ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:="$PORT" \
  address:=0.0.0.0 use_sim_time:=true > results/fg_bridge.log 2>&1 &
BR_PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$SIM_PG -$BR_PG 2>/dev/null; sleep 2; done' EXIT

if [ "${PROBE_ONLY:-0}" = 1 ]; then
  sleep 15
  python3 fg_probe.py "$PORT"
  exit $?
fi
echo "Foxglove 앱 → Open connection → ws://<이 서버 주소>:$PORT   (종료: Ctrl+C)"
wait
