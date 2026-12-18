#!/usr/bin/env python3
"""43-3: run_patrol.sh 결과 폴더를 읽어 CI 통과 여부를 정한다.

통과 조건: 순찰 목표를 모두 성공(mission.json의 success == total).
RTF와 상태 감시 기록은 판정에 쓰지 않고 요약에만 남긴다(느린 러너에서도 기능은 확인되도록).
GitHub Actions에서는 요약을 작업 화면(GITHUB_STEP_SUMMARY)에도 쓴다.

사용법: python3 ci_judge.py <결과 폴더>   → 통과 0, 실패 1
"""
import json
import os
import sys


def load(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def main():
    out = sys.argv[1]
    mission = load(os.path.join(out, 'mission.json'), {})
    perf = load(os.path.join(out, 'perf.json'), {})
    errors = []
    try:
        with open(os.path.join(out, 'health.jsonl')) as f:
            for line in f:
                e = json.loads(line)
                if e['level'] == 'ERROR':
                    errors.append(f"{e['name']}: {e['message']}")
    except OSError:
        pass

    total, success = mission.get('total', 0), mission.get('success', 0)
    ok = total > 0 and success == total
    lines = [
        '## ch43 순찰 시험: ' + ('통과' if ok else '실패'),
        '',
        f'- 목표: {success}/{total}',
        '- 목표별 시뮬레이션 시간(s): ' + str([g.get('sim_s') for g in mission.get('goals', [])]),
        f"- RTF 평균/최소: {perf.get('rtf_mean')} / {perf.get('rtf_min')}",
        f"- 전체 CPU: {perf.get('total_cpu')} %",
        f'- 상태 감시 ERROR: {len(errors)}회',
    ]
    if mission.get('error'):
        lines.append(f"- 오류: {mission['error']}")
    lines += [f'  - {e}' for e in errors[:10]]
    text = '\n'.join(lines)
    print(text)
    if os.environ.get('GITHUB_STEP_SUMMARY'):
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as f:
            f.write(text + '\n')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
