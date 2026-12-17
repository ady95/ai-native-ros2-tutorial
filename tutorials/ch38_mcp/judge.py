"""
38장: 다른 MCP 클라이언트(Claude Code 등)로 37장 작업을 잴 때 쓰는 채점 도우미.

    python3 judge.py start relative                # 시작 자세로 맞추고 시각을 적어 둔다
    (클라이언트로 질문하고 최종 답을 answer.txt에 저장)
    python3 judge.py score relative answer.txt audit.jsonl
"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'ch37_tool_calling'))
from ros_tools import make_tools  # noqa: E402
from tool_bench import HARD, TASKS, reset  # noqa: E402

STATE = '/tmp/judge_state.json'


def main():
    """start: 자세 맞추기, score: 감사 기록과 관절값으로 채점."""
    cmd, name = sys.argv[1], sys.argv[2]
    task = {t[0]: t for t in TASKS + HARD}[name]
    arm = make_tools()
    if cmd == 'start':
        reset(arm, task[1])
        with open(STATE, 'w') as f:
            json.dump({'task': name, 'ts': time.time(), 'joints': arm.joints}, f)
        print('ready', name)
    else:
        st = json.load(open(STATE))
        answer = open(sys.argv[3], encoding='utf-8').read()
        calls = [{'name': r['tool'], 'args': r['args'] or {}, 'ok': r['ok']}
                 for r in map(json.loads, open(sys.argv[4], encoding='utf-8'))
                 if r['ts'] >= st['ts']]
        ok = bool(task[3](st['joints'], dict(arm.joints), answer, calls))
        print(json.dumps({'task': name, 'ok': ok,
                          'calls': [(c['name'], c['args'], c['ok']) for c in calls]},
                         ensure_ascii=False))
    arm.close()


if __name__ == '__main__':
    main()
