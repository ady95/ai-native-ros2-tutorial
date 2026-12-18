#!/usr/bin/env bash
# 41장: TurtleBot3 순찰 임무를 실행하면서 rosbag2로 기록한다.
#   /scan → fault_injector → /scan_in → scan_guard → /scan_guarded → Nav2(AMCL·코스트맵)
# 사용법: ./run_mission.sh <결과 이름>
#   FAULT=none|drop|delay|frame|phantom  START=60 DURATION=10 DELAY=0.5   (41-3 장애 주입)
#   RECORD=nav|all|none   nav: config/record_topics.txt, all: 모든 토픽(-a)
#   STORAGE=mcap|sqlite3  COMPRESS=none|file|message (zstd, rosbag2 압축)
#   PRESET=zstd_fast|zstd_small  MCAP 자체 청크 압축(--storage-preset-profile). 다른 MCAP 도구도 읽는다
#   GUARD_WS=<작업 공간>  scan_guard를 다른 작업 공간(41-4 에이전트 사본)에서 가져온다
#   NO_INJECTOR=1         fault_injector 없이 scan_guard가 /scan을 바로 받는다(41-4). 시작 확인도 건너뛴다
#   MISSION_TIMEOUT=900   순찰 전체 제한(초). Nav2가 기동하지 못하면 이 시간까지 기다린다
# 결과: results/<이름>/ (bag/, mission.json, *.log)
cd "$(dirname "$0")"
HERE=$(pwd)
NAME=${1:?결과 이름}
OUT=$HERE/results/$NAME
source /opt/ros/jazzy/setup.bash
source install/setup.bash
[ -n "${GUARD_WS:-}" ] && source "$GUARD_WS/install/setup.bash"
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-41}" GZ_PARTITION="${GZ_PARTITION:-ch41_$$}" GZ_IP=127.0.0.1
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

# Nav2가 /scan 대신 /scan_guarded를 보게 파라미터 사본을 만든다 (AMCL, 코스트맵, collision_monitor)
sed -e 's#scan_topic: scan$#scan_topic: scan_guarded#' \
    -e 's#topic: /scan$#topic: /scan_guarded#' -e 's#topic: "/scan"#topic: "/scan_guarded"#' \
    "$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" > "$OUT/nav2_params.yaml"

setsid ros2 launch ../01_common_robots/turtlebot3/tb3_headless.launch.py > "$OUT/sim.log" 2>&1 &
PGS+=($!)
if [ -n "${NO_INJECTOR:-}" ]; then
  setsid ros2 run scan_guard scan_guard --ros-args -p use_sim_time:=true \
    -r scan_in:=scan > "$OUT/guard.log" 2>&1 &
  PGS+=($!)
else
  setsid ros2 run scan_guard fault_injector --ros-args -p use_sim_time:=true \
    -p fault:="${FAULT:-none}" -p start_s:="${START:-60}" -p duration_s:="${DURATION:-10}" \
    -p delay_s:="${DELAY:-0.5}" > "$OUT/fault.log" 2>&1 &
  PGS+=($!)
  setsid ros2 run scan_guard scan_guard --ros-args -p use_sim_time:=true \
    > "$OUT/guard.log" 2>&1 &
  PGS+=($!)
fi
sleep 8
# 전처리 노드가 살아 있는지 먼저 본다. 죽었으면 Nav2는 스캔 없이 'map 프레임 없음'으로 기동에 실패한다
if [ -z "${NO_INJECTOR:-}" ] && ! timeout 30 ros2 topic echo --once /scan_guarded --field header.frame_id > /dev/null 2>&1; then
  echo "/scan_guarded가 나오지 않습니다. $OUT/fault.log, guard.log를 확인하세요." >&2; exit 1
fi
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
  map:="$TB3_NAV/map/map.yaml" params_file:="$OUT/nav2_params.yaml" > "$OUT/nav.log" 2>&1 &
PGS+=($!)

REC_PG=
case "${RECORD:-nav}" in
  none) ;;
  *)
    if [ "${RECORD:-nav}" = all ]; then SEL=(-a); else mapfile -t SEL < config/record_topics.txt; SEL=(--topics "${SEL[@]}"); fi
    COMP=(); [ "${COMPRESS:-none}" != none ] && COMP=(--compression-mode "$COMPRESS" --compression-format zstd)
    [ -n "${PRESET:-}" ] && COMP+=(--storage-preset-profile "$PRESET")
    # --use-sim-time: 기록 시각을 시뮬레이션 시각으로 남긴다(헤더 시각과 비교하려면 필요)
    # --include-hidden-topics: navigate_to_pose/_action/* 같은 숨은 토픽도 기록
    setsid ros2 bag record -s "${STORAGE:-mcap}" -o "$OUT/bag" --use-sim-time \
      --include-hidden-topics "${COMP[@]}" "${SEL[@]}" > "$OUT/record.log" 2>&1 &
    REC_PG=$!; PGS+=($REC_PG)
    ;;
esac

timeout "${MISSION_TIMEOUT:-900}" ros2 run patrol_mission patrol --ros-args -p use_sim_time:=true \
  -p goals_file:="$HERE/config/patrol.yaml" -p goal_timeout:=120.0 \
  > "$OUT/mission.json" 2> "$OUT/mission.err"
echo "patrol: exit=$?"
# 기록기를 다른 노드보다 먼저, 끝까지 닫아야 MCAP 끝부분(요약·색인)이 쓰이고 종료 잡음이 안 들어간다.
# 스크립트에서 &로 띄운 프로세스는 SIGINT를 무시한 채 시작한다(비대화형 bash).
# Python인 ros2 bag record는 그래서 INT에 반응하지 않는다 → TERM으로 끝낸다(rosbag2는 TERM에도 정리하고 닫는다)
if [ -n "$REC_PG" ]; then
  ps -o cputime=,rss= -p "$REC_PG" > "$OUT/recorder_usage.txt"   # 기록기 CPU 시간, 메모리(kB)
  kill -TERM -- -"$REC_PG"
  for _ in $(seq 40); do kill -0 "$REC_PG" 2>/dev/null || break; sleep 0.5; done
fi
cat "$OUT/mission.json"
