#!/usr/bin/env bash
# 41-4 PoC 3: 에이전트가 고친 작업 공간을 깨끗하게 다시 빌드하고, 새 시뮬레이션에서 임무를 돌려 판정한다.
# 성공 = 순찰 목표 4/4 SUCCEEDED + 계약(check_contract.py) 통과
# 사용: ./verify.sh <runs 아래 이름>
cd "$(dirname "$0")"
HERE=$(pwd)
NAME=${1:?}
RUN=$HERE/runs/$NAME
source /opt/ros/jazzy/setup.bash
V=$RUN/verify; rm -rf "$V"; mkdir -p "$V"; cp -r "$RUN/ws/src" "$V/src"
(cd "$V" && colcon build > build.log 2>&1); BUILD=$?
if [ $BUILD -ne 0 ]; then echo '{"build": false, "ok": false}' > "$RUN/verify.json"; exit 1; fi
GUARD_WS=$V NO_INJECTOR=1 MISSION_TIMEOUT=300 ../run_mission.sh "poc3_verify_$NAME" > /dev/null 2>&1
R=../results/poc3_verify_$NAME
SUCCESS=$(python3 -c "import json;print(json.load(open('$R/mission.json'))['success'])" 2>/dev/null || echo 0)
CONTRACT=$(python3 check_contract.py "$R/bag"); C_OK=$?
OK=false; [ "$SUCCESS" = 4 ] && [ $C_OK -eq 0 ] && OK=true
echo "{\"build\": true, \"mission_success\": $SUCCESS, \"contract\": $CONTRACT, \"ok\": $OK}" | tee "$RUN/verify.json"
