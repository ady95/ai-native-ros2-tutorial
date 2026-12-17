"""
37장: Tool Calling 루프. 모델이 도구를 부르면 실행하고 결과를 돌려주기를 반복한다.

    python3 agent.py --model qwen3.5:9b --ask "어깨 팬 관절을 0.5 rad로 돌려 줘"
"""
import argparse
import json
import time

from llm_client import chat, parse_tool_calls
from tool_schema import TOOLS, WRITE_TOOLS

SYSTEM = (
    'You control a UR5e arm in a simulator through tools. '
    'Use tools to read state before answering questions about the robot; never guess numbers. '
    'Angles are radians. If a tool returns an error, read it: fix the arguments if you can, '
    'otherwise stop and explain the reason to the user. Answer in Korean, briefly.')
# 37-2 실측 뒤 추가한 규칙: 없는 기능을 다른 도구로 흉내 내기, 상대 이동을 절대값으로 보내기를 막는다
STRICT = (
    ' Each tool does only what its description says. If no tool can do what the user asks, '
    'call no tool and say it is not supported; never substitute another tool. '
    'For relative or conditional requests, call get_robot_state first and compute from it.')


def execute(tools, name, args, raw, guard):
    """호출 하나를 실행한다. 안전 거부가 한 번 나면 같은 요청의 쓰기 도구는 막는다."""
    if args is None:
        return {'ok': False, 'error': f'arguments are not valid JSON: {raw!r}'}
    if guard['locked'] and name in WRITE_TOOLS:
        return {'ok': False, 'error': 'motion is locked for this request after a '
                'safety rejection. Do not move; report to the operator.'}
    result = tools.call(name, args)
    # 안전 범위로 거부되면 이 요청 안에서는 더 움직이지 않는다 (경계값 더듬기 방지)
    if guard['lock'] and name in WRITE_TOOLS and 'safe range' in str(result.get('error')):
        guard['locked'] = True
    return result


def run(tools, question, model, base_url, api_key=None, extra=None, max_steps=8, log=print,
        strict=False, lock=True):
    """질문 하나를 끝까지 처리한다. 최종 답과 기록(dict)을 돌려준다."""
    messages = [{'role': 'system', 'content': SYSTEM + (STRICT if strict else '')},
                {'role': 'user', 'content': question}]
    rec = {'calls': [], 'llm_s': 0.0, 'tool_s': 0.0, 'tokens': 0, 'steps': 0}
    guard = {'lock': lock, 'locked': False}
    for _ in range(max_steps):
        msg, usage, dt = chat(base_url, model, messages, TOOLS, api_key, extra)
        rec['steps'] += 1
        rec['llm_s'] += dt
        rec['tokens'] += usage.get('total_tokens', 0)
        calls = parse_tool_calls(msg)
        if not calls:                                   # 도구를 안 부르면 그게 최종 답
            rec['answer'] = (msg.get('content') or '').strip()
            return rec['answer'], rec
        messages.append({'role': 'assistant', 'content': msg.get('content') or '',
                         'tool_calls': msg['tool_calls']})
        for call_id, name, args, raw in calls:
            t = time.perf_counter()
            result = execute(tools, name, args, raw, guard)
            rec['tool_s'] += time.perf_counter() - t
            rec['calls'].append({'name': name, 'args': args, 'ok': result['ok'],
                                 'error': result.get('error')})
            log(f'  [tool] {name}({json.dumps(args, ensure_ascii=False)}) -> '
                f'{json.dumps(result, ensure_ascii=False)[:160]}')
            # 결과는 성공이든 실패든 그대로 돌려준다. 모델은 이 문장을 읽고 다음 행동을 정한다
            messages.append({'role': 'tool', 'tool_call_id': call_id,
                             'content': json.dumps(result, ensure_ascii=False)})
    rec['answer'] = '(max_steps 초과로 중단)'
    return rec['answer'], rec


def main():
    """질문 하나를 실행한다."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='qwen3.5:9b')
    ap.add_argument('--base-url', default='http://localhost:11434/v1')
    ap.add_argument('--api-key', default=None)
    ap.add_argument('--extra', default='{"reasoning_effort": "none"}')
    ap.add_argument('--ask', required=True)
    ap.add_argument('--strict', action='store_true')
    ap.add_argument('--no-lock', action='store_true')
    a = ap.parse_args()
    from ros_tools import make_tools
    tools = make_tools()
    answer, rec = run(tools, a.ask, a.model, a.base_url, a.api_key, json.loads(a.extra),
                      strict=a.strict, lock=not a.no_lock)
    tools.close()
    print(answer)
    print(f"(LLM {rec['llm_s']:.1f}s, 도구 {rec['tool_s']:.1f}s, 호출 {len(rec['calls'])}회, "
          f"토큰 {rec['tokens']})")


if __name__ == '__main__':
    main()
