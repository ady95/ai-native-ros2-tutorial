#!/usr/bin/env python3
"""29-4: run_observed.sh 결과를 한 표로 모은다. 로봇 쪽 판단, 점검 코드 판단, 독립 관찰 판단을 나란히 본다.

사용법: python3 summarize.py results
"""
import glob
import json
import os
import sys


def load(path):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else 'results'
    rows = []
    for path in sorted(glob.glob(os.path.join(d, '*_[0-9]*.json'))):
        if path.endswith('_obs.json'):
            continue
        run, obs = load(path), load(path[:-5] + '_obs.json')
        name = os.path.basename(path)[:-5]
        if run is None:
            rows.append((name, '실행 실패', '-', '-', '-', '-'))
            continue
        rows.append((name,
                     'OK' if run.get('robot_steps_ok') else '실패',
                     'OK' if run.get('success') else '실패',
                     'OK' if obs and obs.get('success') else '실패',
                     f"{obs['err_xy_m'] * 1000:.1f} mm" if obs and obs.get('observed') else '-',
                     run.get('pick_place_wall_s', '-')))
    head = ('회차', '로봇 단계', '점검 코드', '독립 관찰', '관찰 오차', '소요(s)')
    print('| ' + ' | '.join(head) + ' |')
    print('|' + '---|' * len(head))
    for r in rows:
        print('| ' + ' | '.join(str(c) for c in r) + ' |')


if __name__ == '__main__':
    main()
