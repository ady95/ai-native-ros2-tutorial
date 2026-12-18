#!/usr/bin/env bash
# 44장 평가: 작업 공간을 깨끗이 다시 빌드하고, 시뮬레이션·Nav2·임무 패키지를 띄워 시나리오로 판정한다.
# 사용법: run_eval.sh <작업 공간(src/logistics_mission 포함)> <시나리오.yaml> <결과 폴더>
#   VLM_URL(기본 http://127.0.0.1:11444), VLM_MODEL(기본 qwen3.5:4b)
# 결과: <결과 폴더>/eval.json, build.log, sim.log, nav.log, mission.log, shutdown.json
HERE=$(cd "$(dirname "$0")" && pwd)
SRC_WS=$(cd "${1:?작업 공간}" && pwd)
SCENARIO=$(cd "$(dirname "${2:?시나리오}")" && pwd)/$(basename "$2")
OUT=$(mkdir -p "${3:?결과 폴더}" && cd "$3" && pwd)
COMMON=${COMMON:-$HERE/../../01_common_robots}
# 사용자 bin의 다른 파이썬이 빌드에 끼지 않게 뺀다(42-3 함정 3)
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v '/\.local/bin$' | paste -sd:)"
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-44}" GZ_PARTITION="eval44_$$" GZ_IP=127.0.0.1
export VLM_URL="${VLM_URL:-http://127.0.0.1:11444}" VLM_MODEL="${VLM_MODEL:-qwen3.5:4b}"
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
PGS=()
cleanup() {
  for sig in INT TERM KILL; do
    for pg in "${PGS[@]}"; do kill -"$sig" -- -"$pg" 2>/dev/null; done
    sleep 2
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP PIPE

# 1) 깨끗한 빌드: 에이전트의 build/install은 쓰지 않는다
BUILD=$(mktemp -d)
cp -r "$SRC_WS/src" "$BUILD/src"
(cd "$BUILD" && colcon build > "$OUT/build.log" 2>&1)
BUILD_OK=$?
if [ $BUILD_OK -ne 0 ] || [ ! -d "$BUILD/install/logistics_mission" ]; then
  echo '{"passed": false, "checks": {"build": false}}' > "$OUT/eval.json"; cat "$OUT/eval.json"; exit 1
fi
source "$BUILD/install/setup.bash"

# 2) 시뮬레이션 + Nav2 (지도 경로는 절대 경로로, 43-1)
sed -e "s#yaml_filename: \"map.yaml\"#yaml_filename: \"$TB3_NAV/map/map.yaml\"#" \
  "$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" > "$OUT/nav2_params.yaml"
setsid ros2 launch "$COMMON/turtlebot3/tb3_headless.launch.py" > "$OUT/sim.log" 2>&1 &
PGS+=($!)
timeout 60 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --field header.frame_id > /dev/null 2>&1
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
  map:="$TB3_NAV/map/map.yaml" params_file:="$OUT/nav2_params.yaml" > "$OUT/nav.log" 2>&1 &
PGS+=($!)

# 3) 임무 패키지 (계약된 실행 방법)
setsid ros2 launch logistics_mission mission.launch.py > "$OUT/mission.log" 2>&1 &
MPG=$!
PGS+=($MPG)

# 4) 판정
timeout 1500 python3 "$HERE/evaluator.py" "$SCENARIO" "$OUT/eval.json" | tee "$OUT/eval.txt"

# 5) 깨끗한 종료: SIGINT 한 번에 10초 안에 끝나는가
kill -INT -- -"$MPG" 2>/dev/null
T=0
while pgrep -g "$MPG" > /dev/null && [ $T -lt 10 ]; do sleep 1; T=$((T + 1)); done
LEFT=$(pgrep -g "$MPG" | wc -l)
echo "{\"shutdown_s\": $T, \"left\": $LEFT}" > "$OUT/shutdown.json"
cat "$OUT/shutdown.json"
rm -rf "$BUILD"
