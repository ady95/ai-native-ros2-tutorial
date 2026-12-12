#!/usr/bin/env bash
# 11장: 과제를 Claude Code에 비대화형으로 맡기고, 끝나면 자동 평가까지 한다.
# 사용법: ./run_agent.sh <새 작업 공간 경로> [프롬프트 파일]
#   MODEL(기본 claude-sonnet-5-5), MAX_BUDGET_USD(기본 2), TIME_LIMIT_S(기본 1800), ROS_DOMAIN_ID(기본 57)
# 결과: <작업 공간>/agent.jsonl(전체 기록), acceptance.json
# 40·42장의 하네스(poc1/harness)를 이 과제에 맞게 줄인 것이다.
set -u
export PATH="$HOME/.local/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$1"; PROMPT="$(realpath "${2:-$HERE/task/prompt.txt}")"
MODEL="${MODEL:-claude-sonnet-5-5}"; BUDGET="${MAX_BUDGET_USD:-2}"; LIMIT="${TIME_LIMIT_S:-1800}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"

if [ ! -d "$WS" ]; then                       # 처음이면 작업 공간을 만든다
  mkdir -p "$WS/src"
  cp "$HERE/task/REQUIREMENTS.md" "$WS/"
  printf '%s\n' build/ install/ log/ .tmp/ __pycache__/ > "$WS/.gitignore"   # 빌드 산출물은 기록하지 않는다
  git -C "$WS" init -q && git -C "$WS" add -A && \
    git -C "$WS" -c user.name=ch11 -c user.email=ch11@localhost commit -q -m "task"
fi
WS="$(realpath "$WS")"; cd "$WS"
N=$(ls agent*.jsonl 2>/dev/null | wc -l)       # 같은 작업 공간에서 여러 번 돌리면 기록을 나눈다
LOG="agent$([ "$N" -gt 0 ] && echo "_$N").jsonl"

ALLOW=(Read Edit Write Glob Grep Bash TodoWrite)
DENY=("Bash(sudo:*)" "Bash(apt:*)" "Bash(apt-get:*)" "Bash(pip:*)" "Bash(pip3:*)"
      "Bash(curl:*)" "Bash(wget:*)" "Bash(git push:*)" "Bash(ssh:*)" WebFetch WebSearch
      "Read($HERE/reference/**)")                # 기준 답안은 보지 못하게
mkdir -p .tmp; export TMPDIR="$WS/.tmp"
# 에이전트가 띄운 프로세스를 나중에 골라 정리하려고 표식 환경 변수를 물려준다
export CH11_RUN="$(basename "$WS")_$$"
# --setting-sources: 사용자 설정(플러그인 등)을 빼고 작업 공간 설정만 쓴다 — 누가 돌려도 같은 조건
timeout "$LIMIT" claude -p --model "$MODEL" --setting-sources project,local \
  --output-format stream-json --verbose \
  --permission-mode acceptEdits --allowedTools "${ALLOW[@]}" --disallowedTools "${DENY[@]}" \
  --max-budget-usd "$BUDGET" < "$PROMPT" > "$LOG" 2> agent.err
echo "exit=$?"

# 에이전트가 남긴 프로세스 정리: 표식(CH11_RUN)을 물려받은 프로세스만 고른다.
# 이 스크립트와 그 조상도 같은 환경을 가지므로 뺀다. (`kill $!`로는 ros2 run 아래의 노드가 남는다)
cleanup() {
  python3 - "$1" <<'PY'
import os, signal, sys
sig = getattr(signal, 'SIG' + sys.argv[1])
key = ('CH11_RUN=' + os.environ['CH11_RUN']).encode()
skip, p = set(), os.getpid()
while p > 1:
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
echo "남은 프로세스 정리: $(cleanup INT)개"; sleep 3; cleanup KILL > /dev/null

python3 - "$LOG" <<'PY'
import json, sys
ev = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
r = next((e for e in reversed(ev) if e.get('type') == 'result'), {})
tools = {}
for e in ev:
    if e.get('type') == 'assistant':
        for c in e['message'].get('content', []):
            if c.get('type') == 'tool_use':
                tools[c['name']] = tools.get(c['name'], 0) + 1
print(json.dumps({'turns': r.get('num_turns'), 'cost_usd': r.get('total_cost_usd'),
                  'minutes': round(r.get('duration_ms', 0) / 60000, 1),
                  'tools': tools, 'last_text': (r.get('result') or '')[-200:]},
                 ensure_ascii=False, indent=1))
PY
git add -A >/dev/null 2>&1
git -c user.name=ch11 -c user.email=ch11@localhost commit -q -m "agent: $LOG" >/dev/null 2>&1
"$HERE/acceptance/run_acceptance.sh" "$WS" "$WS/acceptance.json" > /dev/null
python3 -c "import json;d=json.load(open('$WS/acceptance.json'));print('평가', d['passed'], '/', d['total'], [k for k,v in d['items'].items() if not v])"
