"""
39-4: 자연어 지시 → 계획(LLM) → 검증 → (거부 사유를 돌려주며 재계획) → 실행 → 보고.

    python3 pipeline.py --model qwen3.5:9b "pick_above 자세로 갔다가 place_above로 가 줘"
    python3 pipeline.py --dry-run ...        # 계획과 검증까지만
"""
import argparse
import json

from executor import Executor, report
from planner import JOINTS, RETRY, SYSTEM, ask, make_plan
from validator import check_plan

MAX_RETRY = 2


def plan_until_valid(request, joints, model, base_url, api_key=None, extra=None, log=print,
                     retry_unsafe=False):
    """검증을 통과하는 계획을 받을 때까지 최대 MAX_RETRY번 다시 묻는다.

    '고칠 수 있는' 거부(속도, 경로, 형식)만 다시 묻는다. 목표 자체가 위험하면 바로 멈춘다 —
    이유를 알려 주며 다시 물으면 모델이 한계값 바로 앞까지 목표를 바꿔 오기 때문이다 (37-2).
    """
    q = [joints[j] for j in JOINTS]
    messages = [{'role': 'system', 'content': SYSTEM},
                {'role': 'user', 'content': ask(request, joints)}]
    rec = {'plans': [], 'llm_s': 0.0, 'tokens': 0}
    for attempt in range(MAX_RETRY + 1):
        plan, dt, tokens = make_plan(messages, model, base_url, api_key, extra)
        rec['llm_s'] += dt
        rec['tokens'] += tokens
        _, problems = check_plan(plan, q)
        rec['plans'].append({'plan': plan, 'problems': problems})
        log(f'[plan {attempt + 1}] {json.dumps(plan, ensure_ascii=False)}')
        if not problems:
            return plan, rec
        log(f'[rejected] {problems[0]["message"]}')
        if not problems[0]['fixable'] and not retry_unsafe:
            break
        messages.append({'role': 'user', 'content': RETRY.format(problem=problems[0]['message'])})
    return None, rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('request')
    ap.add_argument('--model', default='qwen3.5:9b')
    ap.add_argument('--base-url', default='http://localhost:11434/v1')
    ap.add_argument('--api-key', default=None)
    ap.add_argument('--extra', default='{"reasoning_effort": "none"}')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    ex = Executor()
    try:
        try:
            plan, rec = plan_until_valid(a.request, dict(ex.tools.joints), a.model, a.base_url,
                                         a.api_key, json.loads(a.extra))
        except OSError as err:                  # LLM 서버 없음·시간 초과: 계획이 없으니 안 움직인다
            print('NOT EXECUTED: planner failed:', err)
            return
        if plan is None:
            last = rec['plans'][-1]
            print('NOT EXECUTED:', last['problems'][0]['message'] if last['problems'] else '')
        elif not plan['steps']:
            print('NOTHING TO DO:', plan.get('reply', ''))
        elif a.dry_run:
            print('VALID PLAN (dry run):', plan.get('reply', ''))
        else:
            print('LLM says:', plan.get('reply', ''))
            print(report(plan, ex.run(plan)))
    finally:
        ex.close()


if __name__ == '__main__':
    main()
