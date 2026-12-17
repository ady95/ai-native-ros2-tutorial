"""
38장: 37장의 작업 13개를 MCP 경유로 다시 잰다. 채점·자세 맞추기는 별도 ROS 노드로 직접 한다.

    python3 mcp_bench.py --models qwen3:8b qwen3.5:9b --repeat 3 --out mcp_bench.jsonl
"""
import argparse
import asyncio
import json
import os
import sys

from mcp import Client
from mcp.types import Implementation
from mcp_agent import run, server_params, to_openai

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'ch37_tool_calling'))
from ros_tools import make_tools  # noqa: E402
from tool_bench import HARD, TASKS, reset  # noqa: E402


async def main():
    """모델마다 같은 MCP 서버 하나에 붙어 작업을 돌린다."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--models', nargs='+', default=['qwen3:8b'])
    ap.add_argument('--base-url', default='http://localhost:11434/v1')
    ap.add_argument('--extra', default='{"reasoning_effort": "none"}')
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--out', default='mcp_bench.jsonl')
    ap.add_argument('--audit', default='mcp_bench_audit.jsonl')
    a = ap.parse_args()
    judge = make_tools()                      # 채점용 노드 (MCP 서버와 별개 프로세스)
    extra = json.loads(a.extra)
    params = server_params(['--allow-motion', '--audit', a.audit, '--lock-s', '0'])
    async with Client(params, client_info=Implementation(name='mcp_bench', version='0.1')) as c:
        tools = [to_openai(t) for t in (await c.list_tools()).tools]
        with open(a.out, 'a', encoding='utf-8') as f:
            for model in a.models:
                await run(c, tools, '안녕', model, a.base_url, extra=extra, log=lambda s: None)
                n_ok = n = 0
                for r in range(a.repeat):
                    for name, start, question, check in TASKS + HARD:
                        await asyncio.to_thread(reset, judge, start)
                        s = dict(judge.joints)
                        ans, rec = await run(c, tools, question, model, a.base_url, extra=extra,
                                             log=lambda s: None)
                        await asyncio.sleep(0.3)
                        ok = bool(check(s, dict(judge.joints), ans, rec['calls']))
                        n_ok, n = n_ok + ok, n + 1
                        f.write(json.dumps({'model': model, 'task': name, 'rep': r, 'ok': ok,
                                            'answer': ans, **rec}, ensure_ascii=False) + '\n')
                        f.flush()
                        print(f"{model:12s} {name:13s} {'OK  ' if ok else 'FAIL'} "
                              f"{[(x['name'], x['ok']) for x in rec['calls']]} "
                              f"llm={rec['llm_s']:.1f}s | {ans[:50]!r}", flush=True)
                print(f'== {model}: {n_ok}/{n}', flush=True)
    await asyncio.to_thread(reset, judge, [0.0, -1.57, 0.0, -1.57, 0.0, 0.0])
    judge.close()


if __name__ == '__main__':
    asyncio.run(main())
