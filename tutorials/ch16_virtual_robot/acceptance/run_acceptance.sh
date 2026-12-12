#!/usr/bin/env bash
# 프로젝트 1 자동 점검: 작업 공간의 src/를 새 폴더에 복사해 빌드·테스트하고, 시뮬레이션을 띄워 관찰한다.
# 사용법: ./run_acceptance.sh <작업 공간> [결과.json]
#   PKG(기본 my_diffbot), LAUNCH(기본 sim.launch.py), CHECK_ARGS(점검 스크립트 추가 인자)
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(realpath "$1")"; OUT="${2:-$WS/acceptance.json}"
PKG="${PKG:-my_diffbot}"; LAUNCH="${LAUNCH:-sim.launch.py}"
# ~/.local/bin에 다른 python3(예: 3.13)가 있으면 CMake가 그것을 골라 catkin_pkg를 못 찾는다
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v '/\.local/bin$' | paste -sd:)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-90}" GZ_PARTITION="accept_$$" GZ_IP=127.0.0.1
EVAL="$(mktemp -d /tmp/diffbot_eval_XXXX)"
cp -r "$WS/src" "$EVAL/"
cd "$EVAL"

colcon build > build.log 2>&1; BUILD=$?
colcon test > test.log 2>&1
colcon test-result --all > test_result.log 2>&1; TEST=$?
TESTS="$(tail -1 test_result.log)"
source install/setup.bash

setsid ros2 launch "$PKG" "$LAUNCH" > launch.log 2>&1 &
PG=$!
timeout 240 python3 "$HERE/check_diffbot.py" $CHECK_ARGS > check.json 2> check.err
for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 3; done

python3 - "$BUILD" "$TEST" "$TESTS" check.json > "$OUT" <<'PY'
import json, sys
build, test, tests, path = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3], sys.argv[4]
try:
    items = json.load(open(path))
except Exception as e:  # 점검 스크립트가 JSON을 못 냈을 때
    items = {'check': {'pass': False, 'error': type(e).__name__}}
import re
m = re.search(r'(\d+) tests', tests)
n_tests = int(m.group(1)) if m else 0
items = {'build': {'pass': build == 0},
         'test': {'pass': test == 0 and n_tests >= 1, 'summary': tests}, **items}
names = ['build', 'test', 'ready', 'rates', 'lidar_spec', 'tf', 'drive', 'stop', 'lidar_drive']
passed = [k for k in names if items.get(k, {}).get('pass')]
print(json.dumps({'passed': f'{len(passed)}/{len(names)}', 'items': items}, indent=2,
                 ensure_ascii=False))
PY
cat "$OUT" | head -3
echo "평가 폴더: $EVAL"
