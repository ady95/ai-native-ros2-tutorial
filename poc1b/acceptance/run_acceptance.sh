#!/usr/bin/env bash
# PoC 1-B 자동 평가: 작업 공간의 src/를 새 폴더에 복사해 빌드·테스트 후, 위치 조합 2개로 launch를 각각 실행·관찰·종료한다.
# 사용법: ./run_acceptance.sh <작업 공간 경로> <결과 JSON 경로>
# 평가 대상 작업 공간은 건드리지 않는다(복사본에서 평가).
WS="$(realpath "$1")"; OUT="$(realpath -m "$2")"
HERE="$(cd "$(dirname "$0")" && pwd)"
[ -d "$WS/src" ] || { echo "src/ 가 없습니다: $WS" >&2; exit 2; }

# 평가용 위치 조합(box_x box_y place_x place_y): 과제 예시와 다르게 둔다(하드코딩 방지)
CONFIGS=("${CONFIG1:-0.40 0.30 0.55 -0.15}" "${CONFIG2:-0.55 0.10 0.35 -0.30}")
LIMIT="${LIMIT:-240}"

EVAL="$(mktemp -d /tmp/poc1b_eval_XXXX)"
cp -r "$WS/src" "$EVAL/src"
# 에이전트가 src/ 안에서 빌드한 결과물은 빼고 평가한다
find "$EVAL/src" -mindepth 2 -maxdepth 3 -type d \( -name build -o -name install -o -name log \) \
  -exec rm -rf {} + 2>/dev/null
cd "$EVAL" || exit 2
# 평가는 ROS 2 기본 환경에서 한다: 사용자 bin(~/.local/bin)의 다른 파이썬이 CMake에 잡히지 않게 뺀다
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v '/\.local/bin$' | paste -sd:)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}" GZ_PARTITION="poc1b_eval_$$" GZ_IP=127.0.0.1
mkdir -p eval

# 1) 빌드
t=$(date +%s.%N)
colcon build > eval/build.log 2>&1; BUILD_RC=$?
BUILD_S=$(python3 -c "import time; print(time.time() - $t)")

# 2) 테스트
TEST_RC=-1; TEST_SUMMARY=""
if [ $BUILD_RC -eq 0 ]; then
  source install/setup.bash
  colcon test > eval/test.log 2>&1
  colcon test-result --all > eval/test_result.log 2>&1; TEST_RC=$?
  TEST_SUMMARY="$(grep -E '^Summary:' eval/test_result.log | tail -1)"
fi

# 3) 위치 조합마다 실행 → 관찰 → SIGINT 종료
RUNS="[]"
if [ $BUILD_RC -eq 0 ]; then
  i=0
  for cfg in "${CONFIGS[@]}"; do
    i=$((i + 1)); read -r BX BY PX PY <<< "$cfg"
    START=$(date +%s.%N)
    setsid ros2 launch ur_pick_place bringup.launch.py \
      box_x:="$BX" box_y:="$BY" place_x:="$PX" place_y:="$PY" > "eval/launch_$i.log" 2>&1 &
    PG=$!
    MON="$(timeout $((LIMIT + 60)) python3 "$HERE/monitor.py" --box "$BX" "$BY" --place "$PX" "$PY" \
      --start "$START" --limit "$LIMIT" 2> "eval/monitor_$i.err" | tail -1)"
    [ -n "$MON" ] || MON="{}"
    LAUNCHED=0; grep -q "process started" "eval/launch_$i.log" && LAUNCHED=1
    kill -INT -- -"$PG" 2>/dev/null
    t=$(date +%s)
    while pgrep -g "$PG" > /dev/null && [ $(( $(date +%s) - t )) -lt 30 ]; do sleep 1; done
    SHUT=$(( $(date +%s) - t )); LEFT=$(pgrep -g "$PG" | wc -l)
    pgrep -a -g "$PG" > "eval/leftover_$i.txt"
    for sig in TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 2; done
    # 프로세스 그룹을 빠져나간(setsid 등) 같은 GZ_PARTITION 프로세스가 있으면 다음 실행을 오염시키므로 정리한다
    # (이 스크립트와 같은 프로세스 그룹은 건드리지 않는다)
    ESC=$(python3 - <<'PY'
import os, signal
n = 0; me = os.getpgid(0); key = ('GZ_PARTITION=' + os.environ['GZ_PARTITION']).encode()
for p in filter(str.isdigit, os.listdir('/proc')):
    try:
        if key in open(f'/proc/{p}/environ', 'rb').read().split(b'\0') and os.getpgid(int(p)) != me:
            os.kill(int(p), signal.SIGKILL); n += 1
    except (OSError, ProcessLookupError):
        pass
print(n)
PY
)
    LEFT=$((LEFT + ESC))   # 프로세스 그룹을 빠져나가 남은 것도 잔류로 센다
    sleep 3
    RUNS=$(MON="$MON" CFG="$cfg" SHUT=$SHUT LEFT=$LEFT LAUNCHED=$LAUNCHED RUNS="$RUNS" python3 -c '
import json, os
e = os.environ
runs = json.loads(e["RUNS"]); mon = json.loads(e["MON"] or "{}")
mon["config"] = [float(v) for v in e["CFG"].split()]
mon["shutdown_s"], mon["leftover_processes"] = int(e["SHUT"]), int(e["LEFT"])
mon["launched"] = e["LAUNCHED"] == "1"
runs.append(mon); print(json.dumps(runs))')
  done
fi

BUILD_RC=$BUILD_RC BUILD_S=$BUILD_S TEST_RC=$TEST_RC TEST_SUMMARY="$TEST_SUMMARY" \
RUNS="$RUNS" NCFG=${#CONFIGS[@]} EVAL="$EVAL" WS="$WS" python3 - > "$OUT" <<'PY'
import json, os, re
e = os.environ
m = re.search(r'(\d+) tests?, (\d+) errors?, (\d+) failures?, (\d+) skipped', e['TEST_SUMMARY'])
tests = dict(zip(['tests', 'errors', 'failures', 'skipped'], map(int, m.groups()))) if m else None
runs = json.loads(e['RUNS'])
full = len(runs) == int(e['NCFG'])


def every(key):
    return full and all(r.get('checks', {}).get(key, False) for r in runs)


checks = {
    'build_ok': e['BUILD_RC'] == '0',
    'test_ok': bool(tests) and e['TEST_RC'] == '0' and tests['tests'] >= 1
               and tests['errors'] == 0 and tests['failures'] == 0,
    'done_in_time': every('done_in_time'),
    'place_ok': every('place_ok'),
    'upright_ok': every('upright_ok'),
    'carried_ok': every('carried_ok'),
    'moveit_ok': every('moveit_ok'),
    # 아무것도 띄우지 못했다면 '깨끗한 종료'로 치지 않는다
    'clean_shutdown': full and all(r['launched'] and r['leftover_processes'] == 0 for r in runs),
}
out = {
    'workspace': e['WS'], 'eval_dir': e['EVAL'],
    'build_s': round(float(e['BUILD_S']), 1), 'tests': tests, 'runs': runs,
    'checks': checks, 'passed': sum(checks.values()), 'total': len(checks),
    'success': all(checks.values()),
}
print(json.dumps(out, indent=2, ensure_ascii=False))
PY
echo "결과: $OUT ($(python3 -c "import json;d=json.load(open('$OUT'));print(d['passed'],'/',d['total'],'통과')"))"
