#!/usr/bin/env bash
# 44-3: 시뮬레이션과 Nav2를 띄우고 aim_eval.py(조준을 포함한 폐루프 평가)를 돌린다.
# 사용법: run_aim_eval.sh <결과 폴더> <도착 번호 0~5를 쉼표로, 또는 conflict> [잴 물품, 쉼표로]
#   여러 개를 동시에 돌리려면 ROS_DOMAIN_ID를 서로 다르게 준다
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(mkdir -p "${1:?결과 폴더}" && cd "$1" && pwd)
COMMON=${COMMON:-$HERE/../../01_common_robots}
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-44}" GZ_PARTITION="aim44_$$" GZ_IP=127.0.0.1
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
sed -e "s#yaml_filename: \"map.yaml\"#yaml_filename: \"$TB3_NAV/map/map.yaml\"#" \
  "$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" > "$OUT/nav2_params.yaml"
setsid ros2 launch "$COMMON/turtlebot3/tb3_headless.launch.py" > "$OUT/sim.log" 2>&1 &
PGS+=($!)
timeout 60 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --field header.frame_id > /dev/null 2>&1
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
  map:="$TB3_NAV/map/map.yaml" params_file:="$OUT/nav2_params.yaml" > "$OUT/nav.log" 2>&1 &
PGS+=($!)
timeout 1500 python3 "$HERE/aim_eval.py" "$HERE/../agent_runs/i1/src/logistics_mission" "$OUT" "${2:?도착 번호}" $3 \
  2> "$OUT/aim.err" | tee "$OUT/aim.log"
