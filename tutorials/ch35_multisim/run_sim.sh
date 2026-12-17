#!/usr/bin/env bash
# 35장: 시뮬레이터 하나를 띄우고 계약 점검 → 애플리케이션을 돌린 뒤 정리한다.
# 사용법: ./run_sim.sh gz|mujoco|isaac|mock [반복 횟수]
#   isaac은 다른 터미널에서 isaac/run_isaac.sh를 먼저 띄워 둔다.
#   결과: out/<sim>_contract.json, out/<sim>_app.json, out/<sim>_launch.log
SIM="${1:?gz|mujoco|isaac|mock}"
CYCLES="${2:-3}"
cd "$(dirname "$0")"
source install/setup.bash
export GZ_PARTITION="${GZ_PARTITION:-ch35}" GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p out
SIMTIME=--sim-time
[ "$SIM" = mock ] && SIMTIME=

T0=$(date +%s.%N)
setsid ros2 launch multisim_ur sim.launch.py sim:="$SIM" > "out/${SIM}_launch.log" 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
READY=
for i in $(seq 1 240); do
  if ros2 control list_controllers 2>/dev/null | grep -q "^joint_trajectory_controller.*active"; then
    READY=1; break
  fi
  sleep 0.5
done
[ -z "$READY" ] && { echo "제어기가 120초 안에 active가 되지 않았습니다"; tail -20 "out/${SIM}_launch.log"; exit 1; }
echo "[$SIM] 제어기 준비까지 $(awk "BEGIN{printf \"%.1f\", $(date +%s.%N) - $T0}") s"
ros2 run multisim_ur contract_check $SIMTIME --out "out/${SIM}_contract.json"
ros2 run multisim_ur app_cycle --cycles "$CYCLES" $SIMTIME --out "out/${SIM}_app.json"
