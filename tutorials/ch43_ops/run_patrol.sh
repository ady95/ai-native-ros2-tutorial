#!/usr/bin/env bash
# 43장: 41장 순찰 시스템(TB3 + scan_guard + Nav2 + patrol)을 실행하며 성능·상태를 잰다.
#   /scan → [fault_injector] → scan_guard → /scan_guarded → Nav2
# 사용법: ./run_patrol.sh <결과 이름>
#   WS=<작업 공간>        scan_guard·patrol_mission이 빌드된 곳 (기본 ../ch41_bag, 이미지 안에서는 /ws)
#   COMPOSITION=True|False  Nav2 노드를 한 프로세스(컨테이너)에 담을지. False면 노드별 CPU가 보인다(43-1)
#   GUARD_SIMTIME=true|false  scan_guard의 use_sim_time(43-1)
#   PERF=1                perf_probe.py로 CPU·메모리·RTF를 잰다(43-1)
#   HEALTH=1              health_monitor로 /diagnostics를 낸다(43-4)
#   FAULT=none|drop|delay|frame|phantom  START=60 DURATION=10  (41-3 장애 주입)
#   NAV_LOG_LEVEL=info|warn  Nav2 로그 수준(43-4)
#   POST_S=0              순찰이 끝난 뒤 정리 전까지 더 기다릴 시간(초)
#   MISSION_TIMEOUT=600
# 결과: results/<이름>/ (mission.json, perf.json, health.jsonl, *.log)
cd "$(dirname "$0")"
HERE=$(pwd)
NAME=${1:?결과 이름}
OUT=$HERE/results/$NAME
WS=${WS:-$HERE/../ch41_bag}
COMMON=${COMMON:-$HERE/../01_common_robots}
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}" GZ_PARTITION="${GZ_PARTITION:-ch43_$$}" GZ_IP=127.0.0.1
export ROS_LOG_DIR="$OUT/ros_log"          # 노드 로그 파일을 결과 폴더에 모은다(43-4)
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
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
if [ -n "$(ros2 node list --no-daemon 2>/dev/null)" ]; then
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 에 실행 중인 노드가 있습니다. 먼저 정리하세요." >&2; exit 1
fi

# COMPOSITION=False이면 map:= 인자보다 이 파일의 map_server.yaml_filename("map.yaml")이 우선한다 → 절대 경로로
sed -e 's#scan_topic: scan$#scan_topic: scan_guarded#' \
    -e 's#topic: /scan$#topic: /scan_guarded#' -e 's#topic: "/scan"#topic: "/scan_guarded"#' \
    -e "s#yaml_filename: \"map.yaml\"#yaml_filename: \"$TB3_NAV/map/map.yaml\"#" \
    "$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" > "$OUT/nav2_params.yaml"

T0=$(date +%s.%N)
setsid ros2 launch "$COMMON/turtlebot3/tb3_headless.launch.py" > "$OUT/sim.log" 2>&1 &
PGS+=($!)
if [ "${FAULT:-none}" = none ]; then
  # scan_guard는 시계를 읽지 않으므로(헤더 시각을 그대로 넘긴다) GUARD_SIMTIME=false로 /clock 구독을 없앨 수 있다(43-1)
  setsid ros2 run scan_guard scan_guard --ros-args -p use_sim_time:="${GUARD_SIMTIME:-true}" \
    -r scan_in:=scan > "$OUT/guard.log" 2>&1 &
else
  setsid ros2 run scan_guard fault_injector --ros-args -p use_sim_time:=true \
    -p fault:="$FAULT" -p start_s:="${START:-60}" -p duration_s:="${DURATION:-10}" \
    > "$OUT/fault.log" 2>&1 &
  PGS+=($!)
  setsid ros2 run scan_guard scan_guard --ros-args -p use_sim_time:=true > "$OUT/guard.log" 2>&1 &
fi
PGS+=($!)
if ! timeout 60 ros2 topic echo --once /scan_guarded sensor_msgs/msg/LaserScan --field header.frame_id > /dev/null 2>&1; then
  echo "/scan_guarded가 60초 안에 나오지 않습니다. $OUT/sim.log를 확인하세요." >&2; exit 1
fi
python3 -c "import sys,time; print({\"scan_ready_s\": round(time.time()-float(sys.argv[1]),1)})" "$T0" > "$OUT/startup.txt"
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
  use_composition:="${COMPOSITION:-True}" log_level:="${NAV_LOG_LEVEL:-info}" \
  map:="$TB3_NAV/map/map.yaml" params_file:="$OUT/nav2_params.yaml" > "$OUT/nav.log" 2>&1 &
PGS+=($!)
if [ -n "${HEALTH:-}" ]; then
  setsid python3 "$HERE/health_monitor.py" --ros-args -p use_sim_time:=false > "$OUT/health.log" 2>&1 &
  PGS+=($!)
  setsid python3 "$HERE/diag_logger.py" "$OUT/health.jsonl" > /dev/null 2>&1 &
  PGS+=($!)
fi
PERF_PID=
if [ -n "${PERF:-}" ]; then
  python3 "$HERE/perf_probe.py" --partition "$GZ_PARTITION" --duration 900 --out "$OUT/perf.json" \
    > "$OUT/perf.txt" 2>&1 &
  PERF_PID=$!
fi

timeout "${MISSION_TIMEOUT:-600}" ros2 run patrol_mission patrol --ros-args -p use_sim_time:=true \
  -p goals_file:="$WS/config/patrol.yaml" -p goal_timeout:=120.0 \
  > "$OUT/mission.json" 2> "$OUT/mission.err"
echo "patrol: exit=$?"
sleep "${POST_S:-0}"      # 순찰 뒤에도 잠시 더 돌려 상태 감시의 회복 기록을 남긴다(43-4)
if [ -n "$PERF_PID" ]; then
  kill -TERM "$PERF_PID"; wait "$PERF_PID"
  cat "$OUT/perf.txt"
fi
cat "$OUT/mission.json"
