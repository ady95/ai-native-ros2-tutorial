#!/usr/bin/env bash
# PoC 1 자동 평가: 작업 공간의 src/를 새 폴더에 복사해 빌드·테스트·시뮬레이션 실행·종료까지 확인한다.
# 사용법: ./run_acceptance.sh <작업 공간 경로> <결과 JSON 경로>
# 평가 대상 작업 공간은 건드리지 않는다(복사본에서 평가).
WS="$(realpath "$1")"; OUT="$(realpath -m "$2")"
HERE="$(cd "$(dirname "$0")" && pwd)"
[ -d "$WS/src" ] || { echo "src/ 가 없습니다: $WS" >&2; exit 2; }

# 평가용 순찰 지점: 과제 예시와 다르게 둔다(하드코딩 방지). 시작점 (-2.0, -0.5)
WAYPOINTS="${WAYPOINTS:-1.8 -0.45 0.5 1.7 -1.0 1.6}"
TIMEOUT="${TIMEOUT:-400}"

EVAL="$(mktemp -d /tmp/poc1_eval_XXXX)"
cp -r "$WS/src" "$EVAL/src"
cd "$EVAL" || exit 2
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-90}" GZ_PARTITION="poc1_eval_$$" GZ_IP=127.0.0.1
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

# 3) 시뮬레이션 실행과 관찰
MON_JSON="{}"; SHUTDOWN_S=-1; LEFTOVER=-1; LAUNCHED=0
if [ $BUILD_RC -eq 0 ]; then
  WP_YAML=$(echo "$WAYPOINTS" | sed 's/ /, /g')
  cat > eval/patrol_eval.yaml <<YAML
patrol_node:
  ros__parameters:
    initial_pose: [-2.0, -0.5, 0.0]
    waypoints: [$WP_YAML]
    loops: 1
YAML
  setsid ros2 launch tb3_patrol bringup.launch.py patrol_params:="$EVAL/eval/patrol_eval.yaml" \
    > eval/launch.log 2>&1 &
  PG=$!
  MON_JSON="$(timeout $((TIMEOUT + 60)) python3 "$HERE/monitor.py" --waypoints $WAYPOINTS \
    --timeout "$TIMEOUT" 2> eval/monitor.err | tail -1)"
  [ -n "$MON_JSON" ] || MON_JSON="{}"
  grep -q "process started" eval/launch.log && LAUNCHED=1   # launch가 실제로 무언가를 띄웠는지

  # 4) Ctrl+C와 같게 프로세스 그룹에 SIGINT를 보내고 30초 안에 모두 끝나는지 본다
  kill -INT -- -"$PG" 2>/dev/null
  t=$(date +%s)
  while pgrep -g "$PG" > /dev/null && [ $(( $(date +%s) - t )) -lt 30 ]; do sleep 1; done
  SHUTDOWN_S=$(( $(date +%s) - t ))
  LEFTOVER=$(pgrep -g "$PG" | wc -l)
  pgrep -a -g "$PG" > eval/leftover.txt
  for sig in TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 2; done
fi

BUILD_RC=$BUILD_RC BUILD_S=$BUILD_S TEST_RC=$TEST_RC TEST_SUMMARY="$TEST_SUMMARY" \
MON_JSON="$MON_JSON" SHUTDOWN_S=$SHUTDOWN_S LEFTOVER=$LEFTOVER LAUNCHED=$LAUNCHED EVAL="$EVAL" WS="$WS" \
python3 - > "$OUT" <<'PY'
import json, os, re
e = os.environ
# colcon은 개수가 1이면 단수형(1 error, 1 failure)으로 쓴다
m = re.search(r'(\d+) tests?, (\d+) errors?, (\d+) failures?, (\d+) skipped', e['TEST_SUMMARY'])
tests = dict(zip(['tests', 'errors', 'failures', 'skipped'], map(int, m.groups()))) if m else None
mon = json.loads(e['MON_JSON'] or '{}')
checks = {
    'build_ok': e['BUILD_RC'] == '0',
    'test_ok': bool(tests) and e['TEST_RC'] == '0' and tests['tests'] >= 1
               and tests['errors'] == 0 and tests['failures'] == 0,
}
checks.update(mon.get('checks', {k: False for k in
              ['finished_in_time', 'all_reached', 'final_dist_ok', 'range_rate_ok', 'range_value_ok']}))
# 아무것도 띄우지 못했다면 '깨끗한 종료'로 치지 않는다
checks['clean_shutdown'] = e['LAUNCHED'] == '1' and e['LEFTOVER'] == '0'
out = {
    'workspace': e['WS'], 'eval_dir': e['EVAL'],
    'build_s': round(float(e['BUILD_S']), 1), 'tests': tests,
    'shutdown_s': int(e['SHUTDOWN_S']), 'leftover_processes': int(e['LEFTOVER']),
    'monitor': mon, 'checks': checks,
    'passed': sum(checks.values()), 'total': len(checks),
    'success': all(checks.values()),
}
print(json.dumps(out, indent=2, ensure_ascii=False))
PY
echo "결과: $OUT ($(python3 -c "import json;d=json.load(open('$OUT'));print(d['passed'],'/',d['total'],'통과')"))"
