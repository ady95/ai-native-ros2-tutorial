#!/usr/bin/env python3
"""분류기 재생 평가: 사진 묶음(tools/capture_views.py 결과)으로 분류기만 따로 잰다.

시뮬레이션 없이 같은 사진을 여러 분류기에 넣어 정답률과 흔들림을 비교한다.
물품이 카메라 화각(좌우 약 31도) 안에 있던 사진만 쓴다(eval.json의 item_bearing_deg).

사용법:
  python3 bench_classifier.py <분류기> <결과 폴더 또는 capture_views 폴더>...
  분류기: simple  → 질문 하나로 종류를 묻는 기본형(기준 답안과 같은 질문)
          <src 경로>::<모듈>.<함수>  → 에이전트가 만든 분류 함수(사진 bytes 또는 b64를 받는다)
  환경 변수 VLM_URL, VLM_MODEL, REPEAT(사진마다 반복 횟수, 기본 2)
"""
import base64
from collections import Counter
import importlib
import inspect
import json
import os
import sys
import urllib.request

QUESTION = (
    'This image is from a small warehouse robot camera. Which item is on the floor in front '
    'of the robot? Answer with JSON {"item": one of ["suitcase", "backpack", "teddy_bear", '
    '"other"]}. Use other if it is something else.')
URL = os.environ.get('VLM_URL', 'http://127.0.0.1:11444') + '/api/chat'
MODEL = os.environ.get('VLM_MODEL', 'qwen3.5:4b')


def simple(image_bytes):
    body = {'model': MODEL, 'stream': False, 'format': 'json', 'think': False,
            'options': {'temperature': 0},
            'messages': [{'role': 'user', 'content': QUESTION,
                          'images': [base64.b64encode(image_bytes).decode()]}]}
    req = urllib.request.Request(URL, json.dumps(body).encode(), {'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=120) as r:
        item = json.loads(json.load(r)['message']['content']).get('item')
    return item if item in ('suitcase', 'backpack', 'teddy_bear', 'other') else 'other'


def load(spec):
    """simple, 또는 '<src 경로>::<모듈>.<함수>'. 함수 인자 이름이 b64면 base64 문자열을 넘긴다."""
    if spec == 'simple':
        return simple
    path, _, target = spec.partition('::')
    module, _, name = (target or 'logistics_mission.classifier.classify_once').rpartition('.')
    sys.path.insert(0, os.path.abspath(path))
    fn = getattr(importlib.import_module(module), name)
    wants_b64 = list(inspect.signature(fn).parameters)[0] == 'b64'

    def run(image_bytes):
        arg = base64.b64encode(image_bytes).decode() if wants_b64 else image_bytes
        r = fn(arg)
        return r[0] if isinstance(r, tuple) else r
    return run


def main():
    classify = load(sys.argv[1])
    repeat = int(os.environ.get('REPEAT', '2'))
    per_item, unstable, rows = {}, 0, []
    for d in sys.argv[2:]:
        if os.path.exists(os.path.join(d, 'index.json')):      # capture_views.py 묶음(정답 kind 포함)
            parcels = json.load(open(os.path.join(d, 'index.json')))
        else:                                                    # 평가 결과 폴더
            try:
                parcels = json.load(open(os.path.join(d, 'eval.json')))['parcels']
            except (OSError, ValueError, KeyError):
                continue
            for p in parcels:
                p['file'] = p['parcel'] + '.png'
        for p in parcels:
            png = os.path.join(d, p['file'])
            if abs(p.get('item_bearing_deg', 999)) > 25 or not os.path.exists(png):
                continue
            data = open(png, 'rb').read()
            answers = [classify(data) for _ in range(repeat)]
            want = p.get('kind') or p['expected_kind']
            ok = sum(a == want for a in answers)
            per_item.setdefault(p['item'], [0, 0])
            per_item[p['item']][0] += ok
            per_item[p['item']][1] += repeat
            unstable += len(set(answers)) > 1
            rows.append((png, want, dict(Counter(answers))))
    for r in rows:
        print(*r)
    total = [sum(v[0] for v in per_item.values()), sum(v[1] for v in per_item.values())]
    print(json.dumps({'per_item': per_item, 'correct': total, 'images': len(rows),
                      'unstable_images': unstable}, ensure_ascii=False))


if __name__ == '__main__':
    main()
