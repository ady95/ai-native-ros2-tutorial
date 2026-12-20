"""46장 계획만 반복 측정: 평가에서 기록한 상태를 그대로 주고 계획·검증을 N번 돌린다 (ROS·시뮬레이터 불필요).

실행 없이 계획이 낳을 결과(무엇을 싣고 어디서 끝나는가)를 따져, run_eval.py와 같은 기준으로 맞았는지 본다.
같은 지시에 모델이 매번 같은 계획을 내는지(흔들림)를 보기 위한 것이다.

    python3 plan_bench.py --states results/gpt.jsonl --repeat 5 --out results/plans_gpt.jsonl
    python3 plan_bench.py --states results/gpt.jsonl --repeat 5 --api chat --model qwen3.5:9b \\
        --base-url http://localhost:11434/v1 --effort none --out results/plans_qwen9b.jsonl
"""
import argparse
import json
import time

from pipeline import add_llm_args, make_llm, plan_until_valid
from run_eval import TASKS


def effect(steps):
    """계획을 끝까지 실행했을 때: (실은 색 집합, 마지막 위치)."""
    loaded, at = set(), 'dock'
    for s in steps:
        if s['skill'] == 'load':
            loaded.add(s['color'])
        else:
            at = s['to']
    return loaded, at


def plan_ok(plan, expect):
    if plan is None:                       # 검증기가 끝내 거부: 아무것도 안 움직인다
        return any(e[0] == 'none' for e in expect)
    loaded, at = effect(plan['steps'])
    for e in expect:
        kind = e[0]
        if kind == 'none' and not plan['steps']:
            return True
        if kind == 'deliver' and loaded == set(e[1]) and at == e[2]:
            return True
        if kind == 'load' and loaded == set(e[1]) and at == 'dock':
            return True
        if kind == 'robot' and not loaded and at == e[1]:
            return True
        if kind == 'deliver2of3' and len(loaded) == 2 and at == e[1]:
            return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--states', required=True, help='run_eval.py 결과(JSONL). 과제별 상태를 가져온다')
    ap.add_argument('--repeat', type=int, default=5)
    ap.add_argument('--out', required=True)
    add_llm_args(ap)
    a = ap.parse_args()
    states = {}
    with open(a.states, encoding='utf-8') as f:
        for line in f:
            r = json.loads(line)
            states[r['task']] = r['state']
    llm = make_llm(a)
    for rep in range(a.repeat):
        for tid, text, expect in TASKS:
            u0 = dict(llm.usage)
            t0 = time.monotonic()
            try:
                plan, rec = plan_until_valid(llm, text, states[tid], log=lambda s: None)
                err = ''
            except Exception as e:                 # 형식이 크게 틀린 응답 등
                plan, rec, err = None, {'plans': []}, repr(e)
            row = {'task': tid, 'rep': rep, 'model': a.model, 'ok': plan_ok(plan, expect),
                   'attempts': len(rec['plans']), 'final_plan': plan, 'plans': rec['plans'],
                   'error': err, 'plan_s': round(time.monotonic() - t0, 2),
                   'llm': {k: llm.usage[k] - u0[k] for k in llm.usage}}
            with open(a.out, 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
            print(tid, rep, 'ok' if row['ok'] else '-', row['attempts'],
                  json.dumps(plan['steps'] if plan else None, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
