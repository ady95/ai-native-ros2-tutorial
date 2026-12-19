"""45장: 모델 호출을 한곳에 모은다. 표준 라이브러리만 쓴다.

- api='responses': OpenAI Responses API(프런티어 모델). 이미지는 input_image의 data URL로 보낸다.
- api='chat': OpenAI 호환 Chat Completions(Ollama 등 로컬 모델).
환경 변수: OPENAI_BASE_URL(기본 https://api.openai.com/v1), OPENAI_API_KEY
"""
import base64
import json
import os
import time
import urllib.request

import cv2


def png_b64(img):
    return base64.b64encode(cv2.imencode('.png', img)[1].tobytes()).decode()


class LLM:
    def __init__(self, model, api='responses', base_url=None, api_key=None, effort=None):
        self.model, self.api, self.effort = model, api, effort
        self.base = (base_url or os.environ.get('OPENAI_BASE_URL', 'https://api.openai.com/v1')
                     ).rstrip('/')
        self.key = api_key if api_key is not None else os.environ.get('OPENAI_API_KEY', '')
        self.usage = {'calls': 0, 'input_tokens': 0, 'output_tokens': 0, 'wall_s': 0.0}

    def _post(self, path, body):
        req = urllib.request.Request(self.base + path, json.dumps(body).encode(),
                                     {'Content-Type': 'application/json',
                                      'Authorization': 'Bearer ' + self.key})
        t = time.monotonic()
        with urllib.request.urlopen(req, timeout=300) as r:
            out = json.load(r)
        self.usage['calls'] += 1
        self.usage['wall_s'] = round(self.usage['wall_s'] + time.monotonic() - t, 2)
        u = out.get('usage') or {}
        self.usage['input_tokens'] += u.get('input_tokens', u.get('prompt_tokens', 0))
        self.usage['output_tokens'] += u.get('output_tokens', u.get('completion_tokens', 0))
        return out

    # ---------- 한 번 묻기(이미지 + 글) ----------
    def ask(self, system, text, img=None):
        if self.api == 'responses':
            content = [{'type': 'input_text', 'text': text}]
            if img is not None:
                content.append({'type': 'input_image',
                                'image_url': 'data:image/png;base64,' + png_b64(img)})
            body = {'model': self.model, 'instructions': system,
                    'input': [{'role': 'user', 'content': content}]}
            if self.effort:
                body['reasoning'] = {'effort': self.effort}
            out = self._post('/responses', body)
            return ''.join(c.get('text', '') for o in out.get('output', [])
                           if o.get('type') == 'message' for c in o.get('content', []))
        content = [{'type': 'text', 'text': text}]
        if img is not None:
            content.append({'type': 'image_url',
                            'image_url': {'url': 'data:image/png;base64,' + png_b64(img)}})
        body = {'model': self.model, 'temperature': 0,
                'messages': [{'role': 'system', 'content': system},
                             {'role': 'user', 'content': content}]}
        if self.effort:
            body['reasoning_effort'] = self.effort
        out = self._post('/chat/completions', body)
        return out['choices'][0]['message'].get('content') or ''

    # ---------- 도구 호출 루프 한 단계 ----------
    def start(self, system, text):
        """대화 상태를 만든다. 도구 정의는 step()에 넘긴다."""
        if self.api == 'responses':
            return {'instructions': system, 'input': [{'role': 'user', 'content': text}]}
        return {'messages': [{'role': 'system', 'content': system},
                             {'role': 'user', 'content': text}]}

    def step(self, state, tools):
        """모델을 한 번 부른다. 반환: [(호출 id, 도구 이름, 인자 dict)], 모델의 글."""
        if self.api == 'responses':
            body = {'model': self.model, 'instructions': state['instructions'],
                    'input': state['input'],
                    'tools': [{'type': 'function', **t} for t in tools]}
            if self.effort:
                body['reasoning'] = {'effort': self.effort}
            out = self._post('/responses', body)
            calls, text = [], ''
            for o in out.get('output', []):
                state['input'].append(o)
                if o.get('type') == 'function_call':
                    calls.append((o['call_id'], o['name'], json.loads(o.get('arguments') or '{}')))
                elif o.get('type') == 'message':
                    text += ''.join(c.get('text', '') for c in o.get('content', []))
            return calls, text
        body = {'model': self.model, 'temperature': 0, 'messages': state['messages'],
                'tools': [{'type': 'function', 'function': t} for t in tools]}
        if self.effort:
            body['reasoning_effort'] = self.effort
        msg = self._post('/chat/completions', body)['choices'][0]['message']
        state['messages'].append(msg)
        calls = [(c['id'], c['function']['name'], json.loads(c['function']['arguments'] or '{}'))
                 for c in msg.get('tool_calls') or []]
        return calls, msg.get('content') or ''

    def result(self, state, call_id, value):
        """도구 실행 결과를 대화에 붙인다."""
        payload = json.dumps(value, ensure_ascii=False)
        if self.api == 'responses':
            state['input'].append({'type': 'function_call_output', 'call_id': call_id,
                                   'output': payload})
        else:
            state['messages'].append({'role': 'tool', 'tool_call_id': call_id, 'content': payload})
