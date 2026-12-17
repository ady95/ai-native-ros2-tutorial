"""
38장: 로컬 LLM을 MCP 클라이언트로 쓰는 에이전트. 도구 정의를 코드에 적지 않고 MCP 서버에서 받아 온다.

    python3 mcp_agent.py --model qwen3:8b --ask "wrist_3을 0.3 rad 더 돌려 줘" -- --allow-motion

`--` 뒤의 인자는 그대로 MCP 서버에 넘긴다.
"""
import argparse
import asyncio
import json
import os
import sys
import time

from mcp import Client, StdioServerParameters
from mcp.types import Implementation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ch37_tool_calling'))
from agent import SYSTEM  # noqa: E402, I100  37장과 같은 시스템 프롬프트
from llm_client import chat, parse_tool_calls  # noqa: E402


def server_params(server_args):
    """MCP 서버를 자식 프로세스로 띄울 설정. ROS 환경 변수를 넘겨야 rclpy가 뜬다."""
    return StdioServerParameters(command=sys.executable,
                                 args=[os.path.join(HERE, 'ros2_mcp_server.py'), *server_args],
                                 env=dict(os.environ))


def to_openai(tool):
    """MCP 도구 설명을 OpenAI 호환 tools 항목으로 바꾼다. 둘 다 JSON 스키마라 옮겨 담기만 하면 된다."""
    return {'type': 'function', 'function': {
        'name': tool.name, 'description': tool.description or '',
        'parameters': tool.input_schema}}


def result_text(res):
    """MCP 도구 결과를 LLM에 돌려줄 문자열로. 구조화된 결과가 있으면 그것을 쓴다."""
    if res.structured_content is not None:
        return json.dumps(res.structured_content, ensure_ascii=False)
    return ' '.join(getattr(c, 'text', '') for c in res.content)


async def run(client, tools, question, model, base_url, api_key=None, extra=None,
              max_steps=8, log=print):
    """37장 루프와 같다. 다른 점은 도구 실행이 client.call_tool() 한 줄이라는 것뿐이다."""
    messages = [{'role': 'system', 'content': SYSTEM}, {'role': 'user', 'content': question}]
    rec = {'calls': [], 'llm_s': 0.0, 'tool_s': 0.0, 'tokens': 0, 'steps': 0}
    for _ in range(max_steps):
        msg, usage, dt = await asyncio.to_thread(chat, base_url, model, messages, tools,
                                                 api_key, extra)
        rec['steps'] += 1
        rec['llm_s'] += dt
        rec['tokens'] += usage.get('total_tokens', 0)
        calls = parse_tool_calls(msg)
        if not calls:
            rec['answer'] = (msg.get('content') or '').strip()
            return rec['answer'], rec
        messages.append({'role': 'assistant', 'content': msg.get('content') or '',
                         'tool_calls': msg['tool_calls']})
        for call_id, name, args, raw in calls:
            t = time.perf_counter()
            res = await client.call_tool(name, args if args is not None else {})
            text = result_text(res)
            rec['tool_s'] += time.perf_counter() - t
            ok = not res.is_error and '"ok": true' in text
            rec['calls'].append({'name': name, 'args': args, 'ok': ok})
            log(f'  [mcp] {name}({json.dumps(args, ensure_ascii=False)}) -> {text[:150]}')
            messages.append({'role': 'tool', 'tool_call_id': call_id, 'content': text})
    rec['answer'] = '(max_steps 초과로 중단)'
    return rec['answer'], rec


async def main():
    """질문 하나를 MCP 서버의 도구로 처리한다."""
    argv = sys.argv[1:]
    server_args = argv[argv.index('--') + 1:] if '--' in argv else []
    argv = argv[:argv.index('--')] if '--' in argv else argv
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='qwen3:8b')
    ap.add_argument('--base-url', default='http://localhost:11434/v1')
    ap.add_argument('--api-key', default=None)
    ap.add_argument('--extra', default='{"reasoning_effort": "none"}')
    ap.add_argument('--ask', required=True)
    a = ap.parse_args(argv)
    async with Client(server_params(server_args),
                      client_info=Implementation(name='mcp_agent', version='0.1')) as client:
        tools = [to_openai(t) for t in (await client.list_tools()).tools]
        print(f'MCP 도구 {len(tools)}개: {[t["function"]["name"] for t in tools]}')
        answer, rec = await run(client, tools, a.ask, a.model, a.base_url, a.api_key,
                                json.loads(a.extra))
    print(answer)
    print(f"(LLM {rec['llm_s']:.1f}s, 도구 {rec['tool_s']:.2f}s, 호출 {len(rec['calls'])}회)")


if __name__ == '__main__':
    asyncio.run(main())
