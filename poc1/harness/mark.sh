#!/usr/bin/env bash
# A 그룹(사람) 기록: 시작·개입·종료 시각을 human_log.json에 남기고, 종료 시 자동 평가한다.
# 사용법: ./mark.sh <작업 공간> start | note "<메모>" | help "<도움 받은 내용>" | end
T="$(realpath "$1")"; ACT="$2"; MSG="${3:-}"
HERE="$(cd "$(dirname "$0")" && pwd)"; POC="$(dirname "$HERE")"
LOG="$T/human_log.json"
[ -f "$LOG" ] || echo '{"events": []}' > "$LOG"
python3 - "$LOG" "$ACT" "$MSG" <<'PY'
import json, sys, time
log, act, msg = sys.argv[1], sys.argv[2], sys.argv[3]
d = json.load(open(log))
d['events'].append({'t': time.time(), 'event': act, 'msg': msg})
ev = d['events']
st = [e['t'] for e in ev if e['event'] == 'start']
en = [e['t'] for e in ev if e['event'] == 'end']
if st and en:
    d['wall_s'] = round(en[-1] - st[0])
d['help_count'] = sum(e['event'] == 'help' for e in ev)
json.dump(d, open(log, 'w'), indent=2, ensure_ascii=False)
PY
if [ "$ACT" = end ]; then
  git -C "$T" add -A && git -C "$T" -c user.name=poc1 -c user.email=poc1@localhost commit -q -m "human result"
  "$POC/acceptance/run_acceptance.sh" "$T" "$T/acceptance.json"
  python3 "$HERE/merge_trial.py" "$T" > "$T/trial.json"
fi
