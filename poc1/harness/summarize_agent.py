#!/usr/bin/env python3
"""agent.jsonl(stream-json)에서 비용·토큰·시간·회차와 오염 여부를 뽑는다."""
import json
import os
import re

T = os.environ['T']
# 정답·평가기, 그리고 답이 될 수 있는 튜토리얼 저장소(예제 코드) 접근
LEAK = re.compile(r'poc\d+/(reference|acceptance)|ai-native-ros2-tutorial|01_common_robots')
out = {'exit_code': int(os.environ['RC']), 'wall_s': int(os.environ['WALL'])}
tool_calls, outside, ref_access = 0, [], []
for line in open(os.path.join(T, 'agent.jsonl'), encoding='utf-8', errors='replace'):
    try:
        ev = json.loads(line)
    except json.JSONDecodeError:
        continue
    if ev.get('type') == 'system' and ev.get('subtype') == 'init':
        out['model'] = ev.get('model')
        out['loaded_skills'] = ev.get('skills', [])
        out['slash_commands'] = ev.get('slash_commands', [])
        out['plugins'] = ev.get('plugins', [])
    elif ev.get('type') == 'assistant':
        for c in ev.get('message', {}).get('content', []):
            if c.get('type') == 'tool_use':
                tool_calls += 1
                s = json.dumps(c.get('input', {}), ensure_ascii=False)
                if LEAK.search(s):
                    ref_access.append(s[:200])
    elif ev.get('type') == 'result':
        out.update({k: ev.get(k) for k in
                    ['subtype', 'is_error', 'num_turns', 'duration_ms', 'duration_api_ms',
                     'total_cost_usd', 'usage']})
out['tool_calls'] = tool_calls
# 오염 점검: 정답(reference)·평가기(acceptance)·튜토리얼 예제 경로를 건드렸는지
out['contamination'] = {'reference_or_acceptance_access': ref_access}
print(json.dumps(out, indent=2, ensure_ascii=False))
