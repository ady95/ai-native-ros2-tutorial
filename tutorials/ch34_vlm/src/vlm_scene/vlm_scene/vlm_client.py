"""
OpenAI 호환 Chat Completions API로 VLM에 이미지와 질문을 보내는 도우미.

ROS에 의존하지 않으므로 노드(vlm_node)와 벤치마크(vlm_bench.py)가 함께 쓴다.
Ollama·vLLM 같은 로컬 서버와 OpenAI 호환 엔드포인트를 제공하는 상용 API를
base_url과 model만 바꿔 같은 코드로 호출한다.
"""
import base64
import json
import re
import time
import urllib.request

import cv2


def encode_image(bgr, fmt='.jpg', quality=90):
    """BGR 영상(OpenCV 배열)을 data URL 문자열(base64)로 바꾼다."""
    params = [cv2.IMWRITE_JPEG_QUALITY, quality] if fmt == '.jpg' else []
    ok, buf = cv2.imencode(fmt, bgr, params)
    if not ok:
        raise ValueError('영상 인코딩 실패')
    mime = 'image/jpeg' if fmt == '.jpg' else 'image/png'
    return f'data:{mime};base64,' + base64.b64encode(buf.tobytes()).decode('ascii')


def build_request(model, prompt, image_url, system=None, max_tokens=512, extra=None):
    """이미지 한 장과 질문 하나로 요청 본문(dict)을 만든다."""
    messages = []
    if system:
        messages.append({'role': 'system', 'content': system})
    messages.append({'role': 'user', 'content': [
        {'type': 'image_url', 'image_url': {'url': image_url}},
        {'type': 'text', 'text': prompt},
    ]})
    body = {'model': model, 'messages': messages, 'max_tokens': max_tokens,
            'temperature': 0}
    body.update(extra or {})
    return body


def ask(base_url, body, api_key=None, timeout=120.0):
    """요청을 보내고 (답 문자열, 사용량 dict, 걸린 초)를 돌려준다."""
    headers = {'Content-Type': 'application/json'}
    if api_key:
        headers['Authorization'] = f'Bearer {api_key}'
    req = urllib.request.Request(base_url.rstrip('/') + '/chat/completions',
                                 data=json.dumps(body).encode('utf-8'), headers=headers)
    t = time.perf_counter()
    with urllib.request.urlopen(req, timeout=timeout) as res:
        data = json.loads(res.read().decode('utf-8'))
    dt = time.perf_counter() - t
    text = data['choices'][0]['message'].get('content') or ''
    return text.strip(), data.get('usage', {}), dt


def parse_json(text):
    """답에서 JSON을 꺼낸다. 코드 펜스나 앞뒤 설명이 붙어 와도 첫 {...}/[...]를 찾는다."""
    text = re.sub(r'```(?:json)?', '', text).strip()
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        pass
    m = re.search(r'(\{.*\}|\[.*\])', text, re.S)
    if not m:
        raise ValueError(f'JSON을 찾지 못함: {text[:80]!r}')
    return json.loads(m.group(1))


def boxes_to_pixels(objects, width, height, scale=1000.0):
    """[{label, bbox_2d:[x1,y1,x2,y2]}] (0~scale 정규화 좌표)를 픽셀 (label, cx, cy, w, h)로."""
    out = []
    for o in objects:
        try:
            x1, y1, x2, y2 = [float(v) for v in o['bbox_2d']]
        except (KeyError, TypeError, ValueError):
            continue  # 형식이 틀린 항목은 버린다. 모델 출력은 항상 검사한다
        x1, x2 = sorted((x1 * width / scale, x2 * width / scale))
        y1, y2 = sorted((y1 * height / scale, y2 * height / scale))
        x1, x2 = max(0.0, x1), min(float(width), x2)
        y1, y2 = max(0.0, y1), min(float(height), y2)
        if x2 - x1 < 1 or y2 - y1 < 1:
            continue
        out.append((str(o.get('label', '?')), (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1))
    return out


DETECT_PROMPT = (
    'Detect every distinct object in the image (ignore the ground and the sky). '
    'Return JSON only: {"objects": [{"label": "short english name", '
    '"bbox_2d": [x1, y1, x2, y2]}]}. '
    'Coordinates are relative to the image, from 0 to 1000.')
