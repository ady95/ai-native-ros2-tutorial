"""VLM(Ollama) 기반 물품 종류 판단. ROS에 의존하지 않는다."""
import base64
import json
import os
from collections import Counter

import cv2
import numpy as np
import requests

CATEGORIES = ('suitcase', 'backpack', 'teddy_bear', 'other')

# 종류별 정의를 주고 짧은 근거를 먼저 쓰게 한다. 특징 여부(참/거짓)를 따로 묻는 방식은
# 4B 모델이 잘린 사진에서 바퀴·딱딱한 껍데기를 지어내 배낭을 여행가방으로 만들었다.
# 문구에 매우 민감하므로 바꿀 때는 tools/bench_classifier.py로 다시 재야 한다.
PROMPT = (
    'Robot camera photo; one item is on the floor in front of the robot (it may be close and '
    'partly cut off). Ignore walls, grey cylinders, green blocks. Classify the item as one of: '
    'suitcase, backpack, teddy_bear, other.\n'
    '- suitcase: rigid or semi-rigid rolling luggage case, usually with wheels and a pull handle, '
    'no shoulder straps.\n'
    '- backpack: soft fabric bag with zippered pockets, padded shoulder straps, carry handle on top.\n'
    '- teddy_bear: plush stuffed toy animal.\n'
    '- other: anything else (boxes, furniture, ...).\n'
    'Answer JSON {"evidence": "<what you see, max 20 words>", "item": "<class>"}'
)

_SUITCASE_WORDS = ('suitcase', 'luggage', 'travel_case', 'rolling_case', 'trolley')
_BACKPACK_WORDS = ('backpack', 'rucksack', 'knapsack', 'daypack')
_TEDDY_WORDS = ('teddy', 'plush', 'stuffed')


def normalize(label):
    s = str(label).strip().lower().replace('-', '_').replace(' ', '_')
    if s in CATEGORIES:
        return s
    if any(w in s for w in _TEDDY_WORDS):
        return 'teddy_bear'
    if any(w in s for w in _SUITCASE_WORDS):
        return 'suitcase'
    if any(w in s for w in _BACKPACK_WORDS):
        return 'backpack'
    return 'other'


def _padded(img, scale=0.88):
    """영상을 줄여 아래쪽에 붙이고 위·옆을 회색으로 채운다(물품이 덜 잘려 보이게)."""
    h, w = img.shape[:2]
    small = cv2.resize(img, (int(w * scale), int(h * scale)))
    out = np.full_like(img, 128)
    x = (w - small.shape[1]) // 2
    out[h - small.shape[0]:, x:x + small.shape[1]] = small
    return out


def views(png_or_jpeg_bytes):
    """같은 사진의 시점 변형(원본, 좌우 반전, 여백 추가)을 PNG bytes로 돌려준다."""
    img = cv2.imdecode(np.frombuffer(png_or_jpeg_bytes, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return [png_or_jpeg_bytes]
    out = [png_or_jpeg_bytes]
    for variant in (img[:, ::-1], _padded(img)):
        ok, buf = cv2.imencode('.png', np.ascontiguousarray(variant))
        if ok:
            out.append(buf.tobytes())
    return out


def ask_vlm(image_bytes, url=None, model=None, timeout=60.0):
    url = url or os.environ.get('VLM_URL', 'http://127.0.0.1:11444')
    model = model or os.environ.get('VLM_MODEL', 'qwen3.5:4b')
    body = {
        'model': model, 'stream': False, 'format': 'json', 'think': False,
        'options': {'temperature': 0},
        'messages': [{'role': 'user', 'content': PROMPT,
                      'images': [base64.b64encode(image_bytes).decode()]}],
    }
    r = requests.post(url.rstrip('/') + '/api/chat', json=body, timeout=timeout)
    r.raise_for_status()
    answer = json.loads(r.json()['message']['content'])
    return normalize(answer.get('item', '')), str(answer.get('evidence', ''))


def classify_once(png_or_jpeg_bytes, url=None, model=None, timeout=60.0):
    """사진 한 장을 시점 변형 3개로 물어 다수결한다. (종류, 근거) 반환. 셋이 갈리면 원본 답."""
    answers = [ask_vlm(v, url, model, timeout) for v in views(png_or_jpeg_bytes)]
    labels = [a[0] for a in answers]
    return vote(labels), answers[labels.index(vote(labels))][1]


def vote(labels):
    """가장 많이 나온 종류. 동률이면 먼저 나온 쪽."""
    if not labels:
        return None
    counts = Counter(labels)
    best = max(counts.values())
    for lab in labels:
        if counts[lab] == best:
            return lab
