#!/usr/bin/env bash
# 44장: 요구 명세(task/)만 준 빈 작업 공간에서 에이전트가 logistics_mission을 만든다.
# 사용법: harness/run_agent.sh <회차 이름> [모델] [예산 USD]
#   BASE=<이전 회차 이름>이면 그 회차의 src/를 이어받고, PROMPT=<프롬프트 파일>로 지시를 바꾼다(44-3 개선)
# 결과: runs/<이름>/ws(에이전트 작업 공간), agent.jsonl, agent_exit.json
# 평가는 따로: evaluator/run_eval.sh runs/<이름>/ws evaluator/scenarios/s1.yaml results/<이름>_s1
cd "$(dirname "$0")/.." || exit 1
HERE=$(pwd)
NAME=${1:?회차 이름}; MODEL=${2:-claude-sonnet-5-5}; BUDGET=${3:-8}
RUN=$HERE/runs/$NAME
rm -rf "$RUN"; mkdir -p "$RUN/ws/.claude/skills"
cp -r task/. "$RUN/ws/"
cp -r "$HERE/../../skills"/ros2-*/ "$RUN/ws/.claude/skills/"
[ -n "$BASE" ] && cp -r "$HERE/runs/$BASE/ws/src" "$RUN/ws/src"
PROMPT=${PROMPT:-$HERE/harness/prompt.txt}
# 위험한 명령은 막는다. 시뮬레이터·빌드·VLM 호출(curl)은 허용
cat > "$RUN/ws/.claude/settings.json" <<'JSON'
{
  "permissions": {
    "allow": ["Bash", "Read", "Edit", "Write", "Glob", "Grep", "Skill"],
    "deny": ["Bash(sudo:*)", "Bash(pip:*)", "Bash(pip3:*)", "Bash(apt:*)", "Bash(apt-get:*)",
             "Bash(docker:*)", "Bash(ssh:*)", "Bash(rosdep:*)"]
  }
}
JSON
CLAUDE=${CLAUDE:-$(command -v claude || echo "$HOME/.local/bin/claude")}
# 사용자 bin의 다른 파이썬이 에이전트의 빌드에 끼지 않게 뺀다(42-3 함정 3)
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v '/\.local/bin$' | paste -sd:)"
source /opt/ros/jazzy/setup.bash
# 평가(도메인 44)와 섞이지 않게 도메인·파티션을 따로 쓴다
export ROS_DOMAIN_ID=$((80 + RANDOM % 10)) GZ_PARTITION="agent44_$$" GZ_IP=127.0.0.1
export VLM_URL="${VLM_URL:-http://127.0.0.1:11444}" VLM_MODEL="${VLM_MODEL:-qwen3.5:4b}"
# 백그라운드 작업 알림이 없는 -p 모드에서는 끝을 기다리지 못하므로 끈다
export CLAUDE_CODE_DISABLE_BACKGROUND_TASKS=1
cd "$RUN/ws" || exit 1
SECONDS=0
timeout 5400 "$CLAUDE" -p --model "$MODEL" --setting-sources project,local \
  --permission-mode acceptEdits --allowedTools "Bash Read Edit Write Glob Grep Skill" \
  --disallowedTools "Monitor TaskOutput" \
  --output-format stream-json --verbose --max-budget-usd "$BUDGET" \
  < "$PROMPT" > "$RUN/agent.jsonl" 2> "$RUN/agent.err"
CODE=$?
echo "{\"exit\": $CODE, \"wall_s\": $SECONDS}" > "$RUN/agent_exit.json"
# 에이전트가 남긴 시뮬레이터·노드 정리: 이 회차의 파티션을 가진 프로세스만
for sig in INT TERM KILL; do
  for p in $(pgrep -u "$(id -u)"); do
    [ "$p" = "$$" ] && continue
    tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -qx "GZ_PARTITION=$GZ_PARTITION" && kill -$sig "$p" 2>/dev/null
  done
  sleep 3
done
cat "$RUN/agent_exit.json"
