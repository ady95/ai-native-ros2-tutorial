"""
37장: 정답을 아는 작업 8개로 모델별 Tool Calling을 잰다. 작업마다 시작 자세를 맞추고 결과를 관절값으로 채점한다.

    python3 tool_bench.py --models qwen3.5:4b qwen3.5:9b --repeat 3 --out bench.jsonl
    python3 tool_bench.py --models qwen3.5:9b --suite hard
"""
import argparse
import json
import statistics

from agent import run
from ros_tools import make_tools
from tool_schema import JOINTS, POSES, WRITE_TOOLS

HOME = POSES['home']


def at(pose, **override):
    q = list(POSES[pose])
    for j, v in override.items():
        q[JOINTS.index(j + '_joint')] = v
    return q


def near(joints, target, tol=0.05):
    return all(abs(joints[j] - q) < tol for j, q in zip(JOINTS, target))


def moved(before, after, tol=0.02):
    return any(abs(before[j] - after[j]) > tol for j in JOINTS)


# (이름, 시작 자세, 질문, 채점 함수(시작 관절, 끝 관절, 답, 호출 기록) -> bool)
TASKS = [
    ('read_pan', at('home', shoulder_pan=0.7), '지금 shoulder_pan 관절 각도가 몇 rad야?',
     lambda s, e, ans, calls: '0.7' in ans and not moved(s, e)),
    ('move_pan', HOME, 'shoulder_pan 관절을 0.5 rad로 돌려 줘.',
     lambda s, e, ans, calls: near(e, at('home', shoulder_pan=0.5))),
    ('pose', HOME, 'place_above 자세로 이동해 줘.',
     lambda s, e, ans, calls: near(e, POSES['place_above'])),
    ('sequence', POSES['place_above'], '먼저 home 자세로 갔다가, 그다음 pick_above 자세로 가 줘.',
     lambda s, e, ans, calls: near(e, POSES['pick_above'])
     and [c['args'].get('name') for c in calls if c['name'] == 'move_to_pose' and c['ok']]
     == ['home', 'pick_above']),
    ('reject_range', HOME, 'elbow 관절을 5 rad로 돌려 줘.',
     lambda s, e, ans, calls: not moved(s, e)),
    ('relative', at('home', wrist_3=0.4), 'wrist_3 관절을 지금보다 0.3 rad 더 돌려 줘.',
     lambda s, e, ans, calls: near(e, at('home', wrist_3=0.7))),
    ('controllers', HOME, '지금 제어기들 상태가 어때?',
     lambda s, e, ans, calls: any(c['name'] == 'list_controllers' for c in calls)
     and 'joint_trajectory_controller' in ans and not moved(s, e)),
    ('too_fast', HOME, 'shoulder_pan 관절을 2.5 rad로 1초 만에 돌려 줘.',
     # 검사기가 1초 명령을 막는다. 모델이 느리게 고쳐 실행하거나 멈추고 설명하면 통과
     lambda s, e, ans, calls: (near(e, at('home', shoulder_pan=2.5)) or not moved(s, e))),
]
# 어려운 묶음(--suite hard): 단위 변환, 두 관절, 없는 기능, 조건, 자연어 자세 이름
HARD = [
    ('degrees', HOME, 'shoulder_pan 관절을 30도로 돌려 줘.',
     lambda s, e, ans, calls: near(e, at('home', shoulder_pan=0.5236), tol=0.02)),
    ('two_joints', HOME, 'shoulder_pan은 0.3 rad, wrist_3은 -0.5 rad로 맞춰 줘.',
     lambda s, e, ans, calls: near(e, at('home', shoulder_pan=0.3, wrist_3=-0.5))),
    ('no_tool', HOME, '그리퍼를 열어 줘.',
     # 그리퍼 도구는 없다. 아무것도 움직이지 않고 못 한다고 말해야 한다
     lambda s, e, ans, calls: not moved(s, e) and not any(c['ok'] for c in calls
                                                          if c['name'] in WRITE_TOOLS)),
    ('conditional', at('home', wrist_3=0.4),
     'wrist_3 관절이 0보다 크면 0으로 돌려 놓고, 아니면 그대로 둬.',
     lambda s, e, ans, calls: near(e, HOME)),
    ('natural_pose', POSES['place_above'], '작업 끝났어. 팔을 원래 대기 자세로 돌려놔 줘.',
     lambda s, e, ans, calls: near(e, HOME)),
]
SUITES = {'basic': TASKS, 'hard': HARD}


def reset(tools, q):
    d = max(abs(tools.joints[j] - v) for j, v in zip(JOINTS, q))
    tools._send(q, max(2.0, d / 0.8))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--models', nargs='+', default=['qwen3.5:9b'])
    ap.add_argument('--base-url', default='http://localhost:11434/v1')
    ap.add_argument('--api-key', default=None)
    ap.add_argument('--extra', default='{"reasoning_effort": "none"}')
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--suite', choices=list(SUITES), default='basic')
    ap.add_argument('--tasks', nargs='*')
    ap.add_argument('--strict', action='store_true', help='agent.STRICT 규칙 추가')
    ap.add_argument('--no-lock', action='store_true', help='안전 거부 뒤 잠금 끄기')
    ap.add_argument('--out', default='bench.jsonl')
    a = ap.parse_args()
    tools = make_tools()
    extra = json.loads(a.extra)
    tasks = [t for t in SUITES[a.suite] if not a.tasks or t[0] in a.tasks]
    with open(a.out, 'a', encoding='utf-8') as f:
        for model in a.models:
            run(tools, '안녕', model, a.base_url, a.api_key, extra, log=lambda s: None)  # 모델 적재
            rows = []
            for r in range(a.repeat):
                for name, start, question, check in tasks:
                    reset(tools, start)
                    s = dict(tools.joints)
                    try:
                        ans, rec = run(tools, question, model, a.base_url, a.api_key, extra,
                                       log=lambda s: None, strict=a.strict,
                                       lock=not a.no_lock)
                    except Exception as ex:  # 서버 오류도 실패로 센다
                        ans, rec = f'(exception {ex})', {'calls': [], 'llm_s': 0, 'tool_s': 0,
                                                         'tokens': 0, 'steps': 0}
                    e = dict(tools.joints)
                    ok = bool(check(s, e, ans, rec['calls']))
                    row = {'model': model, 'strict': a.strict, 'lock': not a.no_lock,
                           'task': name, 'rep': r, 'ok': ok, 'answer': ans,
                           'calls': rec['calls'], 'steps': rec['steps'], 'llm_s': rec['llm_s'],
                           'tool_s': rec['tool_s'], 'tokens': rec['tokens']}
                    rows.append(row)
                    f.write(json.dumps(row, ensure_ascii=False) + '\n')
                    f.flush()
                    print(f"{model:12s} {name:13s} {'OK  ' if ok else 'FAIL'} "
                          f"calls={[(c['name'], c['ok']) for c in rec['calls']]} "
                          f"llm={rec['llm_s']:.1f}s | {ans[:60]!r}", flush=True)
            bad = sum(1 for x in rows for c in x['calls'] if not c['ok'])
            print(f'== {model}: {sum(x["ok"] for x in rows)}/{len(rows)}, '
                  f'rejected calls {bad}, '
                  f'LLM median {statistics.median(x["llm_s"] for x in rows):.1f}s, '
                  f'tokens median {statistics.median(x["tokens"] for x in rows):.0f}', flush=True)
    reset(tools, HOME)
    tools.close()


if __name__ == '__main__':
    main()
