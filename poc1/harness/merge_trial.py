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
# 코드 규모: 초기 상태 대비 src/ 아래 추가·삭제 줄 수.
# 에이전트가 src/ 안에서 colcon을 돌리면 build·install·log가 생기므로 빼고 센다(1회차 C에서 확인).
SRC = ['src', ':(exclude,glob)**/build/**', ':(exclude,glob)**/install/**',
       ':(exclude,glob)**/log/**', ':(exclude,glob)**/__pycache__/**']
diff = subprocess.run(['git', '-C', T, 'diff', '--shortstat', 'HEAD~1', '--', *SRC],
                      capture_output=True, text=True).stdout.strip()
files = subprocess.run(['git', '-C', T, 'ls-files', '--', *SRC],
                       capture_output=True, text=True).stdout.split()
print(json.dumps({'meta': meta, 'agent': agent, 'human': human,
                  'code': {'files': len(files), 'diff': diff},
                  'acceptance': {k: acc.get(k) for k in ['checks', 'passed', 'total', 'success',
                                                         'tests', 'build_s']} if acc else None},
                 indent=2, ensure_ascii=False))
