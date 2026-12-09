#!/usr/bin/env bash
# PoC 시행 작업 공간을 새로 만든다(기본 poc1, POC_DIR=<poc 폴더>로 다른 과제). 모든 그룹이 같은 초기 상태(REQUIREMENTS.md + 빈 src/)에서 시작한다.
# 사용법: ./new_trial.sh <A|B|C> <번호>      → $TRIALS/<그룹>_<번호>/
#   A: 개발자 직접 개발 (에이전트 없음)
#   B: 일반 AI 코딩 에이전트 (Skill·CLAUDE.md·플러그인 없이)
#   C: ROS 2 전용 Agent Skills 적용 (.claude/skills/ 에 skills/ 복사)
set -e
GROUP="$1"; ID="$2"
[[ "$GROUP" =~ ^[ABC]$ && -n "$ID" ]] || { echo "사용법: $0 <A|B|C> <번호>" >&2; exit 2; }
HERE="$(cd "$(dirname "$0")" && pwd)"
POC="$(realpath "${POC_DIR:-$(dirname "$HERE")}")"; REPO="$(dirname "$POC")"
TRIALS="${TRIALS:-$HOME/work/$(basename "$POC")_trials}"
T="$TRIALS/${GROUP}_${ID}"
[ -e "$T" ] && { echo "이미 있습니다: $T" >&2; exit 1; }
mkdir -p "$T/src"
cp "$POC/task/REQUIREMENTS.md" "$T/"
if [ "$GROUP" = C ]; then
  mkdir -p "$T/.claude/skills"
  cp -r "$REPO/skills/"*/ "$T/.claude/skills/"      # Skill 폴더만 (README 제외)
fi
cd "$T"
git init -q && git add -A && git -c user.name=poc1 -c user.email=poc1@localhost commit -q -m "initial state"
cat > trial_meta.json <<JSON
{"task": "$(basename "$POC")", "group": "$GROUP", "id": "$ID", "created": "$(date -Iseconds)",
 "tutorial_commit": "$(git -C "$REPO" rev-parse --short HEAD 2>/dev/null)",
 "skills": $( [ "$GROUP" = C ] && ls "$T/.claude/skills" | python3 -c 'import sys,json;print(json.dumps(sys.stdin.read().split()))' || echo '[]')}
JSON
echo "$T"
