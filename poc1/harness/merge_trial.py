#!/usr/bin/env python3
"""시행 하나의 메타·에이전트 기록·평가 결과·코드 규모를 trial.json으로 합친다."""
import json
import os
import subprocess
import sys

T = sys.argv[1]


def load(name):
    p = os.path.join(T, name)
    return json.load(open(p, encoding='utf-8')) if os.path.exists(p) else None


meta, agent, acc, human = (load('trial_meta.json'), load('agent_summary.json'),
                           load('acceptance.json'), load('human_log.json'))
# 코드 규모: 초기 상태 대비 src/ 아래 추가·삭제 줄 수
diff = subprocess.run(['git', '-C', T, 'diff', '--shortstat', 'HEAD~1', '--', 'src'],
                      capture_output=True, text=True).stdout.strip()
files = subprocess.run(['git', '-C', T, 'ls-files', 'src'], capture_output=True, text=True).stdout.split()
print(json.dumps({'meta': meta, 'agent': agent, 'human': human,
                  'code': {'files': len(files), 'diff': diff},
                  'acceptance': {k: acc.get(k) for k in ['checks', 'passed', 'total', 'success',
                                                         'tests', 'build_s']} if acc else None},
                 indent=2, ensure_ascii=False))
