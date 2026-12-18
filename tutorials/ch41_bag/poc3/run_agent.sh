#!/usr/bin/env bash
# 41-4 PoC 3: 버그 든 작업 공간의 사본에서 에이전트에게 원인 찾기와 수정을 맡긴다.
# 사용: ./run_agent.sh <버그> <L|R> <회차> [모델]
#   L: 임무 결과와 로그만 (mission.json, nav.log, guard.log)
#   R: L + rosbag2 기록(evidence/bag)
# 에이전트는 사본(runs/<이름>/ws)만 고친다. 로봇·시뮬레이터는 실행하지 않는다(프롬프트로 금지,
# 실수로 실행해도 다른 도메인에서 돈다). 검증은 verify.sh가 새 시뮬레이션에서 한다.
cd "$(dirname "$0")"
HERE=$(pwd)
BUG=${1:?}; COND=${2:?}; REP=${3:?}; MODEL=${4:-claude-sonnet-5-5}
RUN=$HERE/runs/${BUG}_${COND}_${REP}
rm -rf "$RUN"; mkdir -p "$RUN"
cp -r "cases/$BUG/ws" "$RUN/ws"
mkdir -p "$RUN/ws/evidence"
cp cases/"$BUG"/evidence/{mission.json,nav.log,guard.log} "$RUN/ws/evidence/"
[ "$COND" = R ] && cp -r "cases/$BUG/evidence/bag" "$RUN/ws/evidence/bag"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$((90 + RANDOM % 10)) GZ_PARTITION=poc3_agent_$$
cd "$RUN/ws" || exit 1
SECONDS=0
timeout 1800 claude -p --model "$MODEL" --setting-sources project,local \
  --permission-mode acceptEdits --allowedTools "Bash Read Edit Write Glob Grep" \
  --output-format stream-json --verbose --max-budget-usd 5 \
  < "$HERE/prompt_$COND.txt" > "$RUN/agent.jsonl" 2> "$RUN/agent.err"
echo "{\"exit\": $?, \"wall_s\": $SECONDS}" > "$RUN/agent_exit.json"
