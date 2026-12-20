"""46장 전체 흐름: 자연어 지시 → 상태 관찰 → 계획(LLM) → 검증(재계획 최대 2회) → 실행 → 보고.

    python3 pipeline.py "빨간 상자를 A 구역으로 보내 줘"                       # 프런티어 모델(.env)
    python3 pipeline.py --api chat --model qwen3.5:9b \\
        --base-url http://localhost:11434/v1 "파란 상자를 B로"                # 로컬 모델(Ollama)
    python3 pipeline.py --dry-run "..."                                       # 계획·검증까지만
"""
import argparse
import json
import os

from planner import LLM, RETRY, ask, make_plan
from validator import check_plan

MAX_RETRY = 2
WEIGHTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ch45_vision_arm',
                       'yolo', 'best.pt')


def plan_until_valid(llm, request, state, log=print):
    history = [('user', ask(request, state))]
    rec = {'plans': []}
    for attempt in range(MAX_RETRY + 1):
        plan, raw = make_plan(llm, history)
        problems = check_plan(plan, state)
        rec['plans'].append({'plan': plan, 'problems': problems})
        log(f'[plan {attempt + 1}] {json.dumps(plan, ensure_ascii=False)}')
        if not problems:
            return plan, rec
        log(f'[rejected] {problems[0]["message"]}')
        if not problems[0]['fixable']:
            break
        history += [('assistant', raw), ('user', RETRY.format(problem=problems[0]['message']))]
    return None, rec


def make_llm(a):
    key = os.environ.get('OPENAI_API_KEY', '') if a.api == 'responses' else 'ollama'
    return LLM(a.model, api=a.api, base_url=a.base_url, api_key=key,
               effort=a.effort or None)


def add_llm_args(ap):
    ap.add_argument('--api', choices=['responses', 'chat'], default='responses')
    ap.add_argument('--model', default='gpt-6.3-astra')
    ap.add_argument('--base-url', default=None, help='기본: OPENAI_BASE_URL 환경 변수')
    ap.add_argument('--effort', default='', help='예: none (Ollama qwen의 생각 끄기)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('request')
    ap.add_argument('--dry-run', action='store_true')
    add_llm_args(ap)
    a = ap.parse_args()
    from executor import Cell, report
    cell = Cell(WEIGHTS)
    try:
        cell.wait_ready()
        cell.observe()
        state = cell.state()
        print('[state]', json.dumps(state, ensure_ascii=False))
        plan, rec = plan_until_valid(make_llm(a), a.request, state)
        if plan is None:
            print('NOT EXECUTED:', rec['plans'][-1]['problems'][0]['message'])
        elif a.dry_run or not plan['steps']:
            print('reply:', plan.get('reply', ''), '(dry run)' if a.dry_run else '')
        else:
            print('reply:', plan.get('reply', ''))
            print(report(plan, cell.run(plan, [])))
    finally:
        cell.close()


if __name__ == '__main__':
    main()
