#!/usr/bin/env bash
# 프로젝트 1: 빈 작업 공간에 요구사항을 두고 Claude Code에게 로봇 패키지를 맡긴 뒤, 자동 점검까지 한다.
# 사용법: ./run_agent.sh <새 작업 공간 경로>
#   MODEL(기본 claude-sonnet-5-5), MAX_BUDGET_USD(기본 3), TIME_LIMIT_S(기본 3600)
#   PROMPT_FILE(기본 task/prompt.txt), RESUME=<세션 ID>(이전 세션 이어서)
# 결과: <작업 공간>/agent.jsonl(대화 기록), acceptance.json(점검 결과)
# 주의: API 비용이 든다. 에이전트가 이 PC에서 명령을 실행하므로 위험한 명령은 막는다.
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$1"; [ -z "$WS" ] && { echo "작업 공간 경로를 주세요" >&2; exit 2; }
mkdir -p "$WS/src" "$WS/.tmp"; WS="$(realpath "$WS")"
cp --update=none "$HERE/task/REQUIREMENTS.md" "$HERE/task/CLAUDE.md" "$WS/"
export PATH="$HOME/.local/bin:$PATH"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-60}" GZ_PARTITION="p1_$(basename "$WS")" GZ_IP=127.0.0.1
export TMPDIR="$WS/.tmp"
ALLOW=(Read Edit Write Glob Grep Bash TodoWrite)
DENY=("Bash(sudo:*)" "Bash(apt:*)" "Bash(apt-get:*)" "Bash(pip:*)" "Bash(pip3:*)"
      "Bash(curl:*)" "Bash(wget:*)" "Bash(git push:*)" "Bash(ssh:*)" WebFetch WebSearch
      "Read($HOME/work/ai-native-ros2-tutorial/**)")
RES=(); [ -n "$RESUME" ] && RES=(--resume "$RESUME")
PROMPT="$(realpath "${PROMPT_FILE:-$HERE/task/prompt.txt}")" || exit 2

cd "$WS"
N=$(ls agent*.jsonl 2>/dev/null | wc -l); LOG="agent$([ "$N" -gt 0 ] && echo "_$((N+1))").jsonl"
# 프롬프트는 표준 입력으로 넘긴다(명령줄에 남으면 에이전트의 프로세스 정리에 걸릴 수 있다, 42장)
timeout "${TIME_LIMIT_S:-3600}" claude -p "${RES[@]}" \
  --model "${MODEL:-claude-sonnet-5-5}" --setting-sources project,local \
  --output-format stream-json --verbose \
  --permission-mode acceptEdits --allowedTools "${ALLOW[@]}" --disallowedTools "${DENY[@]}" \
  --max-budget-usd "${MAX_BUDGET_USD:-3}" \
  < "$PROMPT" > "$LOG" 2> "${LOG%.jsonl}.err"
echo "에이전트 종료: exit=$?  기록: $WS/$LOG"
python3 "$HERE/summarize.py" "$WS/$LOG"

# 에이전트가 남긴 시뮬레이션 정리: 이 작업 공간의 GZ_PARTITION을 물려받은 프로세스만 종료
python3 - <<'PY'
import os, signal
key = ('GZ_PARTITION=' + os.environ['GZ_PARTITION']).encode()
skip, p = set(), os.getpid()
while p > 1:
    skip.add(p)
    p = int(open(f'/proc/{p}/stat').read().rsplit(')', 1)[1].split()[1])
for pid in filter(str.isdigit, os.listdir('/proc')):
    try:
        if int(pid) not in skip and key in open(f'/proc/{pid}/environ', 'rb').read().split(b'\0'):
            os.kill(int(pid), signal.SIGKILL)
    except OSError:
        pass
PY

"$HERE/acceptance/run_acceptance.sh" "$WS" "$WS/acceptance.json"
