"""
37장: OpenAI 호환 Chat Completions에 tools를 실어 보내는 최소 클라이언트 (표준 라이브러리만).

Ollama(로컬)와 공개 API는 base_url, model, api_key만 바꾸면 같은 코드로 부른다.
"""
import json
import time
import urllib.request


def chat(base_url, model, messages, tools=None, api_key=None, extra=None, timeout=180.0):
    """한 번 호출한다. (assistant 메시지 dict, usage dict, 걸린 초)를 돌려준다."""
    body = {'model': model, 'messages': messages, 'temperature': 0}
    if tools:
        body['tools'] = tools
    body.update(extra or {})
    headers = {'Content-Type': 'application/json'}
    if api_key:
        headers['Authorization'] = f'Bearer {api_key}'
    req = urllib.request.Request(base_url.rstrip('/') + '/chat/completions',
                                 data=json.dumps(body).encode('utf-8'), headers=headers)
    t = time.perf_counter()
    with urllib.request.urlopen(req, timeout=timeout) as res:
        data = json.loads(res.read().decode('utf-8'))
    return data['choices'][0]['message'], data.get('usage', {}), time.perf_counter() - t


def parse_tool_calls(message):
    """모델 답(assistant 메시지)에서 [(id, 이름, 인자 dict 또는 None, 원문 인자)]를 꺼낸다."""
    calls = []
    for i, c in enumerate(message.get('tool_calls') or []):
        fn = c.get('function', {})
        raw = fn.get('arguments', '{}')
        if isinstance(raw, dict):           # 일부 서버는 문자열 대신 객체를 준다
            args = raw
        else:
            try:
                args = json.loads(raw or '{}')
            except json.JSONDecodeError:
                args = None                  # 깨진 JSON: 검사 단계에서 오류로 돌려준다
        calls.append((c.get('id') or f'call_{i}', fn.get('name', ''), args, raw))
    return calls
