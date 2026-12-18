#!/usr/bin/env bash
# 43-1: use_sim_time이 노드 CPU에 주는 부담을 잰다.
# TB3 시뮬레이션을 띄우고, 아무 일도 안 하는 listener 노드 4개(Python·C++ × use_sim_time 켬·끔)를
# 함께 띄워 30초 동안 CPU를 잰다. listener는 아무도 발행하지 않는 /chatter만 구독한다.
# 사용법: ./clock_cost.sh <결과 이름>
cd "$(dirname "$0")"
HERE=$(pwd)
OUT=$HERE/results/${1:?결과 이름}
COMMON=${COMMON:-$HERE/../01_common_robots}
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}" GZ_PARTITION="${GZ_PARTITION:-ch43_$$}" GZ_IP=127.0.0.1
rm -rf "$OUT"; mkdir -p "$OUT"
PGS=()
cleanup() {
  for sig in INT TERM KILL; do
    for pg in "${PGS[@]}"; do kill -"$sig" -- -"$pg" 2>/dev/null; done
    sleep 2
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP PIPE

setsid ros2 launch "$COMMON/turtlebot3/tb3_headless.launch.py" > "$OUT/sim.log" 2>&1 &
PGS+=($!)
timeout 60 ros2 topic echo --once /clock rosgraph_msgs/msg/Clock > /dev/null 2>&1 || { echo "/clock 없음" >&2; exit 1; }
for lang in py cpp; do
  for st in true false; do
    setsid ros2 run "demo_nodes_$lang" listener --ros-args -r __node:="${lang}_simtime_$st" \
      -p use_sim_time:=$st > "$OUT/${lang}_$st.log" 2>&1 &
    PGS+=($!)
  done
done
sleep 5
ros2 topic hz /clock --window 2000 > "$OUT/clock_hz.txt" 2>&1 &
HZ=$!
python3 "$HERE/perf_probe.py" --partition "$GZ_PARTITION" --duration 30 --out "$OUT/perf.json"
kill "$HZ"; tail -3 "$OUT/clock_hz.txt"
