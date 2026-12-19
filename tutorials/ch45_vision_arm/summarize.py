#!/usr/bin/env python3
"""PoC 2 결과(jsonl)를 방식별 표로 요약한다.

사용법: python3 summarize.py results/scripted.jsonl results/classic.jsonl ...
열: 색 지정(9) / 위치 관계(6) / 없는 물체(3) / 합계, 과제 시간 중앙값, 모델 호출(회·초·토큰, 과제당 평균)
"""
import json
import statistics
import sys

GROUPS = {'color': ('red', 'green', 'blue'), 'spatial': ('far', 'near_place'), 'absent': ('absent',)}


def main():
    print('| 결과 파일 | 색 지정 | 위치 관계 | 없는 물체 | 합계 | 시간 중앙값(s) | 호출/과제 | 모델 시간/과제(s) '
          '| 입력 토큰/과제 | 출력 토큰/과제 |')
    print('|' + '---|' * 10)
    for path in sys.argv[1:]:
        rows = [json.loads(line) for line in open(path)]
        cells = []
        for rules in GROUPS.values():
            g = [r for r in rows if r['rule'] in rules]
            cells.append(f"{sum(r['success'] for r in g)}/{len(g)}")
        total = f"{sum(r['success'] for r in rows)}/{len(rows)}"
        wall = statistics.median(r['wall_s'] for r in rows)
        llm = [r['llm'] for r in rows if r.get('llm')]
        if llm:
            n = len(rows)
            extra = [f"{sum(u['calls'] for u in llm) / n:.1f}",
                     f"{sum(u['wall_s'] for u in llm) / n:.1f}",
                     f"{sum(u['input_tokens'] for u in llm) / n:.0f}",
                     f"{sum(u['output_tokens'] for u in llm) / n:.0f}"]
        else:
            extra = ['-'] * 4
        print(f'| {path} | ' + ' | '.join(cells + [total, f'{wall:.1f}'] + extra) + ' |')


if __name__ == '__main__':
    main()
