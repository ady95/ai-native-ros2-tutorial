#!/usr/bin/env bash
# B·C 그룹: Claude Code를 비대화형으로 실행하고, 끝나면 자동 평가까지 한다.
# 사용법: MODEL=<모델 ID> [POC_DIR=<poc 폴더>] ./run_agent.sh <시행 작업 공간>
#   MAX_BUDGET_USD(기본 10), TIME_LIMIT_S(기본 3600), NO_BG=1(백그라운드 대기 금지)
# 결과: <작업 공간>/agent.jsonl(전체 기록), agent_summary.json, acceptance.json, trial.json
#
# DRY_RUN=1: 에이전트 대신 기준 답안을 복사해 기록·평가·집계 파이프라인만 점검한다(API 비용 없음).
# 주의: API 비용이 든다. 에이전트가 서버에서 명령을 실행하므로 허용 목록 밖의 명령은 막는다.
set -u
# 로그인 셸이 아닌 곳(nohup, cron)에서도 claude를 찾도록
export PATH="$HOME/.local/bin:$PATH"
T="$(realpath "$1")"
HERE="$(cd "$(dirname "$0")" && pwd)"
POC="$(realpath "${POC_DIR:-$(dirname "$HERE")}")"
[ "${DRY_RUN:-0}" = 1 ] && MODEL="${MODEL:-dry-run}"
: "${MODEL:?MODEL 환경 변수로 모델 ID를 지정하세요}"
BUDGET="${MAX_BUDGET_USD:-10}"; LIMIT="${TIME_LIMIT_S:-3600}"
GROUP="$(python3 -c "import json;print(json.load(open('$T/trial_meta.json'))['group'])")"
[ "$GROUP" = A ] && { echo "A 그룹은 사람이 직접 개발합니다(mark.sh 사용)." >&2; exit 2; }

# 그룹별 컨텍스트 통제
if [ "$GROUP" = B ]; then
  # Skill·CLAUDE.md·훅을 끄고, 사용자 수준 플러그인도 목록에서 뺀다
  # (--safe-mode만 쓰면 사용자 플러그인이 init 목록에 남는다. 1회차 B에서 확인)
  CTX=(--safe-mode --setting-sources project,local)
else
  CTX=(--setting-sources project,local)      # 사용자 설정 제외, 작업 공간의 .claude/skills 사용
fi
ALLOW=(Read Edit Write Glob Grep Bash TodoWrite)
DENY=("Bash(sudo:*)" "Bash(apt:*)" "Bash(apt-get:*)" "Bash(pip:*)" "Bash(pip3:*)"
      "Bash(docker:*)" "Bash(curl:*)" "Bash(wget:*)" "Bash(git push:*)" "Bash(ssh:*)"
      WebFetch WebSearch "Read($HOME/work/ai-native-ros2-tutorial/**)")
# NO_BG=1: 백그라운드 대기를 막는다. 비대화 모드(-p)에서는 에이전트가 "결과를 기다리겠다"며 턴을 끝내면
# 세션이 그대로 끝난다(PoC 1-B Haiku 10회 중 7회, 2026-12-11). Monitor를 빼고 백그라운드 작업을 끈다.
if [ "${NO_BG:-0}" = 1 ]; then
  DENY+=(Monitor TaskOutput); export CLAUDE_CODE_DISABLE_BACKGROUND_TASKS=1
fi

cd "$T"
# 다른 실험과 섞이지 않도록 시행마다 ROS·Gazebo 통신을 격리한다(모든 그룹 같은 조건)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-95}" GZ_PARTITION="$(basename "$POC")_$(basename "$T")" GZ_IP=127.0.0.1
start=$(date +%s)
if [ "${DRY_RUN:-0}" = 1 ]; then
  cp -r "$POC/reference/src/"* src/
  printf '%s
' '{"type":"system","subtype":"init","model":"dry-run","skills":[],"slash_commands":[],"plugins":[]}'     '{"type":"result","subtype":"success","is_error":false,"num_turns":0,"duration_ms":0,"total_cost_usd":0,"usage":{"output_tokens":0}}'     > agent.jsonl
  : > agent.err; RC=0
else
# 프롬프트는 표준 입력으로 넘긴다. 명령줄 인자로 넘기면 프롬프트 속 패키지 이름이 claude의 명령줄에 남아,
# 에이전트가 `pkill -f <패키지 이름>`으로 정리하다 자기 자신을 죽인다(PoC 1-B B_1, 2026-12-09).
# 임시 파일도 시행마다 따로 둔다(TMPDIR).
mkdir -p "$T/.tmp"; export TMPDIR="$T/.tmp"
timeout "$LIMIT" claude -p \
  --model "$MODEL" "${CTX[@]}" \
  --output-format stream-json --verbose \
  --permission-mode acceptEdits --allowedTools "${ALLOW[@]}" --disallowedTools "${DENY[@]}" \
  --max-budget-usd "$BUDGET" --no-session-persistence \
  < "$POC/task/prompt.txt" > agent.jsonl 2> agent.err
RC=$?
fi
END=$(date +%s)

# 에이전트가 남긴 프로세스 정리(시뮬레이션 등).
# 명령줄에 작업 공간 경로가 든 프로세스를 찾으면 이 스크립트를 부른 셸까지 걸리므로,
# 위에서 export한 GZ_PARTITION을 환경으로 물려받은 프로세스(=에이전트가 띄운 것)만 고른다.
# 정리 명령 자신과 그 조상(이 스크립트)도 같은 환경을 물려받으므로 빼야 한다.
# (grep | xargs kill로 하면 xargs가 자기 자신을 죽인다 — 2026-12-09 확인)
kill_agent_procs() {
  python3 - "$1" <<'PY'
import os, signal, sys
sig = getattr(signal, 'SIG' + sys.argv[1])
key = ('GZ_PARTITION=' + os.environ['GZ_PARTITION']).encode()
skip, p = set(), os.getpid()
while p > 1:                                    # 자신과 모든 조상
    skip.add(p)
    p = int(open(f'/proc/{p}/stat').read().rsplit(')', 1)[1].split()[1])
n = 0
for pid in filter(str.isdigit, os.listdir('/proc')):
    try:
        if int(pid) not in skip and key in open(f'/proc/{pid}/environ', 'rb').read().split(b'\0'):
            os.kill(int(pid), sig); n += 1
    except OSError:
        pass
print(n)
PY
}
for sig in INT KILL; do kill_agent_procs "$sig" > /dev/null; sleep 5; done

RC=$RC WALL=$((END - start)) T="$T" python3 "$HERE/summarize_agent.py" > agent_summary.json
git add -A >/dev/null 2>&1; git -c user.name=poc1 -c user.email=poc1@localhost commit -q -m "agent result" >/dev/null 2>&1
"$POC/acceptance/run_acceptance.sh" "$T" "$T/acceptance.json"
python3 "$HERE/merge_trial.py" "$T" > "$T/trial.json"
cat "$T/trial.json"
