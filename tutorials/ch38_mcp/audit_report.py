"""
38장: 감사 기록(audit.jsonl)을 사람이 검토하기 좋게 요약한다.

    python3 audit_report.py audit.jsonl
"""
import collections
import datetime
import json
import sys

MOTION = ('move_joint', 'move_joint_by', 'move_to_pose', 'stop_motion')


def main():
    """클라이언트·도구별 횟수, 거부된 호출, 실제로 실행된 이동을 출력한다."""
    rows = [json.loads(line) for line in open(sys.argv[1], encoding='utf-8') if line.strip()]
    if not rows:
        print('기록 없음')
        return
    t0 = datetime.datetime.fromtimestamp(rows[0]['ts'])
    t1 = datetime.datetime.fromtimestamp(rows[-1]['ts'])
    print(f'{len(rows)}건, {t0:%Y-%m-%d %H:%M:%S} ~ {t1:%H:%M:%S}')
    count = collections.Counter((r['client'], r['tool'], r['ok']) for r in rows)
    print('\n[클라이언트 / 도구 / 성공 여부별 횟수]')
    for (client, tool, ok), n in sorted(count.items()):
        print(f'  {client:12s} {tool:18s} {"OK  " if ok else "거부"} {n}')
    print('\n[거부된 호출]')
    for r in rows:
        if not r['ok']:
            when = datetime.datetime.fromtimestamp(r['ts'])
            print(f'  {when:%H:%M:%S} {r["client"]} {r["tool"]} {json.dumps(r["args"])}'
                  f'\n      → {str(r["error"]).splitlines()[0][:110]}')
    print('\n[실행된 이동]')
    for r in rows:
        if r['ok'] and r['tool'] in MOTION:
            when = datetime.datetime.fromtimestamp(r['ts'])
            print(f'  {when:%H:%M:%S} {r["client"]} {r["tool"]} {json.dumps(r["args"])} '
                  f'({r["ms"] / 1000:.1f}s)')


if __name__ == '__main__':
    main()
