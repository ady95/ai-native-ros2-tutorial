#!/usr/bin/env bash
# map_saver_cli가 왜 가끔 "Failed to spin map subscription"으로 실패하는지 조건별로 잰다(23-2).
# 사용법: ./run_saver_cases.sh <조건> [횟수, 기본 20]
#   default  map_saver_cli 기본값(2초 대기)
#   wait10   save_map_timeout만 10초로
#   volatile 기본값에서 구독만 VOLATILE로(보존된 지도를 받지 못한다)
#   probe    새 구독자가 발행자를 발견하기까지와 지도를 받기까지를 나눠 잰다
#   probe_fast  probe와 같고 Fast DDS의 알림 주기만 3초에서 0.3초로
# 결과: results/saver_<조건>.txt. 저장 조건은 "번호,성공(1/0),걸린 초", probe는 JSON
cd "$(dirname "$0")"
CASE="${1:?조건}"; TRIALS="${2:-20}"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
[ "$CASE" = probe_fast ] && export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fast_announce.xml"
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}" GZ_PARTITION="ch23_saver_$$" GZ_IP=127.0.0.1
TB3=../01_common_robots/turtlebot3/tb3_headless.launch.py
OUT=results/saver_$CASE; mkdir -p "$OUT"; TXT=$OUT.txt; : > "$TXT"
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

save() {   # save <번호> [추가 인자...]: 로그의 [시각]으로 구독 시작부터 결과까지를 잰다
  local i=$1 log=$OUT/$1.log ok=0; shift
  timeout 60 ros2 run nav2_map_server map_saver_cli -f "$OUT/map" \
    --ros-args -p use_sim_time:=true "$@" > "$log" 2>&1 && ok=1
  awk -v i="$i" -v ok="$ok" -F'[][]' '/Saving map from/{a=$4} /Received a|Failed to spin/{b=$4}
    END{printf "%s,%s,%.2f\n", i, ok, b - a}' "$log" | tee -a "$TXT"
}

setsid ros2 launch "$TB3" world:=turtlebot3_world > "$OUT/sim.log" 2>&1 &
PGS+=($!)
sleep 10
setsid ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true > "$OUT/slam.log" 2>&1 &
PGS+=($!)
sleep 15      # 첫 지도가 발행될 때까지(발행 주기 5초)
for i in $(seq "$TRIALS"); do
  sleep "0.$((RANDOM % 9))"       # 발행·알림 주기의 아무 때나 걸리도록
  case "$CASE" in
    default)  save "$i";;
    wait10)   save "$i" -p save_map_timeout:=10.0;;
    volatile) save "$i" -p map_subscribe_transient_local:=false;;
    probe|probe_fast) ros2 run map_lab map_probe | tee -a "$TXT";;
    *) echo "모르는 조건: $CASE" >&2; exit 2;;
  esac
done
