#!/bin/bash
# 40-6: 함정을 심은 코드를 검토시켜 Skill 유무(B/C)에 따른 차이를 잰다.
# 사용: ./run_review.sh <B|C> <모델 ID> <출력 폴더>
# 예:   ./run_review.sh C claude-haiku-5-5 out/haiku_C_1
GROUP=$1; MODEL=$2; OUT=$3
HERE=$(cd "$(dirname "$0")" && pwd)
SKILLS=$HERE/../../skills
WS=$(mktemp -d)
cp -r "$HERE/review_task/." "$WS/"
if [ "$GROUP" = C ]; then
  mkdir -p "$WS/.claude/skills"
  cp -r "$SKILLS"/ros2-*/ "$WS/.claude/skills/"
fi
mkdir -p "$OUT"
cd "$WS" || exit 1
# 읽기 도구와 Skill만 준다. 사용자 설정·Skill은 읽지 않는다(project,local).
claude -p --model "$MODEL" --setting-sources project,local \
  --tools "Read,Glob,Grep,Skill" --permission-mode default \
  --output-format stream-json --verbose --max-budget-usd 3 \
  < "$HERE/prompt.txt" > "$OUT/agent.jsonl" 2> "$OUT/stderr.txt"
rm -rf "$WS"
