#!/usr/bin/env python3
"""Claude Code stream-json 기록에서 턴 수, 비용, 시간, 도구 사용 횟수, 마지막 요약을 뽑는다.

사용법: python3 summarize.py agent.jsonl
"""
import collections
import json
import sys

tools = collections.Counter()
result = {}
session = None
for line in open(sys.argv[1], encoding='utf-8'):
    try:
        ev = json.loads(line)
    except json.JSONDecodeError:
        continue
    if ev.get('type') == 'system' and ev.get('subtype') == 'init':
        session = ev.get('session_id')
    if ev.get('type') == 'assistant':
        for c in ev['message'].get('content', []):
            if c.get('type') == 'tool_use':
                tools[c['name']] += 1
    if ev.get('type') == 'result':
        result = ev
out = {'session_id': session, 'subtype': result.get('subtype'),
       'num_turns': result.get('num_turns'),
       'duration_min': round(result.get('duration_ms', 0) / 60000, 1),
       'cost_usd': result.get('total_cost_usd'), 'tools': dict(tools),
       'final_text': (result.get('result') or '')[:3000]}
print(json.dumps(out, indent=2, ensure_ascii=False))
