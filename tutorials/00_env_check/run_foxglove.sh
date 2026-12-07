#!/usr/bin/env bash
# Headless Gazebo + foxglove_bridge: 서버는 화면 없이 돌리고, 다른 PC의 Foxglove로 본다.
# 사용법: ./run_foxglove.sh            (Ctrl+C로 둘 다 종료)
#         FOXGLOVE_PORT=8766 ./run_foxglove.sh
# Foxglove 앱: Open connection → Foxglove WebSocket → ws://<서버 주소>:<포트>
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export GZ_PARTITION="${GZ_PARTITION:-env_check}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
PORT="${FOXGLOVE_PORT:-8765}"

# 포트가 이미 쓰이고 있으면 bridge가 조용히 실패하므로 먼저 확인
if ss -ltn | grep -q ":$PORT "; then
  echo "포트 $PORT 이(가) 이미 사용 중입니다. FOXGLOVE_PORT=8766 처럼 다른 포트를 지정하세요." >&2
  exit 1
fi

mkdir -p results
setsid ros2 launch env_check_bot sim.launch.py headless:=true > results/fg_sim.log 2>&1 &
SIM_PGID=$!
setsid ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:="$PORT" address:=0.0.0.0 \
  > results/fg_bridge.log 2>&1 &
BR_PGID=$!

cleanup() {
  for sig in INT TERM KILL; do
    kill -"$sig" -- -"$SIM_PGID" -"$BR_PGID" 2>/dev/null
    sleep 3
  done
}
trap cleanup EXIT INT TERM

echo "foxglove_bridge: ws://$(hostname -I | awk '{print $1}'):$PORT  (종료: Ctrl+C)"
wait
