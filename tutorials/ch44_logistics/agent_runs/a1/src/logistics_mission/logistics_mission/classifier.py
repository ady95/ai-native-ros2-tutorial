"""VLM(Ollama) 기반 물품 종류 판단. ROS에 의존하지 않는다."""
import base64
import json
import os
from collections import Counter

import requests

CATEGORIES = ('suitcase', 'backpack', 'teddy_bear', 'other')

PROMPT = (
    'A robot camera looks at ONE item on the floor in front of it (it may be close and partly cut '
    'off). Ignore the background (walls, grey cylinders, green blocks).\n'
    'Answer these questions about the item only, as JSON with true/false values:\n'
    '{"has_visible_wheels": <true only if you can clearly see small wheels/casters at the bottom>,\n'
    ' "has_zippered_pockets_or_straps": <true if it has outside pockets, buckles, or shoulder straps>,\n'
    ' "has_fur_like_plush_body": <true if it is a plush toy with fur and limbs/head>,\n'
    ' "is_cardboard_box": <true if it is a plain cardboard box>,\n'
    ' "hard_shell": <true if the body is a rigid hard shell like plastic luggage>,\n'
    ' "item": "<one or two words naming the item>"}'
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


def _flag(answer, key):
    v = answer.get(key, False)
    if isinstance(v, str):
        return v.strip().lower() == 'true'
    return bool(v)


def decide(answer):
    """VLM의 특징 답변에서 종류를 정한다. 특징이 결정적이지 않으면 물품 이름을 따른다."""
    name = normalize(answer.get('item', ''))
    if _flag(answer, 'has_fur_like_plush_body'):
        return 'teddy_bear'
    if _flag(answer, 'is_cardboard_box'):
        return 'other'
    if _flag(answer, 'has_visible_wheels'):
        return 'suitcase'
    if _flag(answer, 'hard_shell'):
        return 'suitcase' if name in ('suitcase', 'backpack') else 'other'
    if _flag(answer, 'has_zippered_pockets_or_straps'):
        return 'backpack' if name != 'other' else 'other'
    return name


def classify_once(png_or_jpeg_bytes, url=None, model=None, timeout=60.0):
    url = url or os.environ.get('VLM_URL', 'http://127.0.0.1:11444')
    model = model or os.environ.get('VLM_MODEL', 'qwen3.5:4b')
    body = {
        'model': model, 'stream': False, 'format': 'json', 'think': False,
        'options': {'temperature': 0},
        'messages': [{'role': 'user', 'content': PROMPT,
                      'images': [base64.b64encode(png_or_jpeg_bytes).decode()]}],
    }
    r = requests.post(url.rstrip('/') + '/api/chat', json=body, timeout=timeout)
    r.raise_for_status()
    answer = json.loads(r.json()['message']['content'])
    return decide(answer), str(answer.get('item', ''))


def vote(labels):
    """가장 많이 나온 종류. 동률이면 먼저 나온 쪽."""
    if not labels:
        return None
    counts = Counter(labels)
    best = max(counts.values())
    for lab in labels:
        if counts[lab] == best:
            return lab
