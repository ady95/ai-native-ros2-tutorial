#!/usr/bin/env python3
"""모든 시행(trial.json)을 그룹별로 모아 표로 출력한다.  사용법: python3 collect.py [시행 폴더]"""
import glob
import json
import os
import statistics
import sys

root = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/work/poc1_trials')
rows = []
for p in sorted(glob.glob(os.path.join(root, '*', 'trial.json'))):
    d = json.load(open(p, encoding='utf-8'))
    a, ag, hu = d.get('acceptance') or {}, d.get('agent') or {}, d.get('human') or {}
    usage = ag.get('usage') or {}
    rows.append({
        'trial': os.path.basename(os.path.dirname(p)), 'group': d['meta']['group'],
        'success': a.get('success'), 'passed': f"{a.get('passed')}/{a.get('total')}",
        'wall_s': ag.get('wall_s') or hu.get('wall_s'),
        'cost_usd': ag.get('total_cost_usd'), 'turns': ag.get('num_turns'),
        'out_tokens': usage.get('output_tokens'),
        'help': hu.get('help_count'), 'files': d['code']['files'],
        'contaminated': bool((ag.get('contamination') or {}).get('reference_or_acceptance_access')),
    })
keys = list(rows[0]) if rows else []
print(' | '.join(keys))
for r in rows:
    print(' | '.join(str(r[k]) for k in keys))
print()
for g in 'ABC':
    rs = [r for r in rows if r['group'] == g]
    if not rs:
        continue
    ok = sum(bool(r['success']) for r in rs)
    walls = [r['wall_s'] for r in rs if r['wall_s']]
    costs = [r['cost_usd'] for r in rs if r['cost_usd'] is not None]
    print(f"{g}: 성공 {ok}/{len(rs)}, 시간 중앙값 {statistics.median(walls) if walls else '-'} s, "
          f"비용 합계 {round(sum(costs), 2) if costs else '-'} USD")
