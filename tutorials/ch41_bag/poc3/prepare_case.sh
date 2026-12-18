#!/usr/bin/env bash
# 41-4 PoC 3: 버그를 심은 작업 공간을 만들고, 그 코드로 임무를 한 번 돌려 실패 기록을 남긴다.
# 사용: ./prepare_case.sh <frame|clock|swap|mirror>
# 결과: cases/<버그>/ws (버그 든 작업 공간), cases/<버그>/evidence (mission.json, *.log, bag)
cd "$(dirname "$0")"
HERE=$(pwd)
BUG=${1:?버그 이름}
CASE=$HERE/cases/$BUG
source /opt/ros/jazzy/setup.bash
rm -rf "$CASE"; mkdir -p "$CASE/ws/src"
cp -r ../src/scan_guard "$CASE/ws/src/"
python3 make_bug.py "$CASE/ws/src/scan_guard" "$BUG" || exit 1
(cd "$CASE/ws" && colcon build > /dev/null && colcon test > /dev/null; colcon test-result | tail -1)
GUARD_WS=$CASE/ws NO_INJECTOR=1 MISSION_TIMEOUT=300 ../run_mission.sh "poc3_case_$BUG" | tail -1
mkdir -p "$CASE/evidence"
R=../results/poc3_case_$BUG
cp "$R/mission.json" "$R/nav.log" "$R/guard.log" "$CASE/evidence/"
cp -r "$R/bag" "$CASE/evidence/bag"
rm -rf "$CASE/ws/build" "$CASE/ws/install" "$CASE/ws/log"
