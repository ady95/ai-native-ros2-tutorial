#!/usr/bin/env bash
# 바퀴 모양을 바꾼 점검용 로봇을 제자리에서 돌려, 실제 회전량이 오도메트리보다 얼마나 큰지 잰다.
# 원본(00_env_check)은 고치지 않고 results/ 안에 복사본을 만들어 쓴다.
# 사용법: ./run_wheel_width.sh [바퀴 폭 m, 기본 0.04] [cylinder|sphere]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
WIDTH="${1:-0.04}"; SHAPE="${2:-cylinder}"
OUT="$PWD/results/width_${WIDTH}_${SHAPE}"
mkdir -p "$OUT/src" && touch results/COLCON_IGNORE
cp -r ../00_env_check/src/env_check_bot src/kinematics_basics "$OUT/src/"
python3 - "$OUT/src/env_check_bot/urdf/env_check_bot.urdf.xacro" "$WIDTH" "$SHAPE" <<'P' || exit 1
import sys
path, width, shape = sys.argv[1:]
text = open(path).read()
old = 'name="wheel_width" value="0.04"'
assert old in text
text = text.replace(old, f'name="wheel_width" value="{width}"')
if shape == 'sphere':                       # 충돌 모양만 구로: 바닥과 한 점에서 닿는다
    start = text.index('<collision>', text.index('<xacro:macro name="wheel"'))
    end = text.index('</collision>', start)
    text = (text[:start] + '<collision><geometry><sphere radius="${wheel_radius}"/></geometry>'
            + text[end:])
open(path, 'w').write(text)
P
(cd "$OUT" && colcon build > build.log 2>&1) || exit 1
source "$OUT/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}"
export GZ_PARTITION="${GZ_PARTITION:-ch17_width}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

setsid ros2 launch env_check_bot sim.launch.py headless:=true > "$OUT/sim.log" 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
timeout 120 ros2 run kinematics_basics odom_check --ros-args -p use_sim_time:=true \
  -p v:=0.0 -p w:=0.5 -p duration:=6.0 > "$OUT/odom_check.json" || exit 1
gz model -m env_check_bot -p 2>/dev/null | sed -n '/Pose/,$p' > "$OUT/pose.txt"
python3 - "$OUT" "$WIDTH" "$SHAPE" <<'P' | tee "$OUT/ratio.json"
import json
import math
import re
import sys
out, width, shape = sys.argv[1], float(sys.argv[2]), sys.argv[3]
odom = json.load(open(out + '/odom_check.json'))['controller_odom'][2]
rows = re.findall(r'\[([^\[\]]*\d[^\[\]]*)\]', open(out + '/pose.txt').read())
x, y, _ = map(float, rows[0].split())
yaw = math.degrees(float(rows[1].split()[2]))
yaw += 360 * round((odom - yaw) / 360)      # 오도메트리에 가장 가까운 바퀴 수로 편다
print(json.dumps({'width_m': width, 'shape': shape, 'odom_deg': odom, 'gazebo_deg': round(yaw, 2),
                  'ratio': round(yaw / odom, 4),
                  'inner_edge_model': 1.0 if shape == 'sphere' else round(0.35 / (0.35 - width), 4),
                  'moved_m': round(math.hypot(x, y), 4)}))
P
