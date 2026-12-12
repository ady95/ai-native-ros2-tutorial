#!/usr/bin/env bash
# 11장 자동 평가: 작업 공간의 src/를 새 폴더에 복사해 빌드·테스트한 뒤, 노드를 띄워 계약을 검사한다.
# 사용법: ./run_acceptance.sh <작업 공간> [결과 JSON 경로]
WS="$(realpath "$1")"; OUT="${2:-$WS/acceptance.json}"
HERE="$(cd "$(dirname "$0")" && pwd)"
EVAL="$(mktemp -d /tmp/ch11_eval_XXXX)"
cp -r "$WS/src" "$EVAL/"
cd "$EVAL"
set +u; source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"

build=false; test=false; contract='{}'
colcon build > build.log 2>&1 && build=true
if $build; then
  colcon test > test.log 2>&1
  colcon test-result > test_result.log 2>&1 && test=true
  source install/setup.bash
  setsid ros2 run battery_monitor battery_monitor_node --ros-args -p window:=3 > node.log 2>&1 &
  NODE=$!
  contract="$(timeout 120 python3 "$HERE/check_battery.py" | tail -1)"
  kill -INT -$NODE 2>/dev/null; sleep 2; kill -KILL -$NODE 2>/dev/null
fi
python3 - "$build" "$test" "$contract" "$EVAL" > "$OUT" <<'PY'
import json, sys
build, test = sys.argv[1] == 'true', sys.argv[2] == 'true'
try:
    c = json.loads(sys.argv[3])
except ValueError:
    c = {'items': {}, 'passed': 0}
items = {'build': build, 'test': test, **c.get('items', {})}
total = 10
passed = sum(bool(v) for v in items.values())
print(json.dumps({'passed': passed, 'total': total, 'success': passed == total,
                  'items': items, 'states': c.get('states'), 'eval_dir': sys.argv[4]},
                 ensure_ascii=False, indent=1))
PY
cat "$OUT"
