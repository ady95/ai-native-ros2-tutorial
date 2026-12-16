"""
ROS 없이 VLM의 장면 이해 정확도와 응답 시간을 잰다 (34-2, 34-3).

30장 vision_world의 첫 화면(frame.png)에 정답을 알고 있는 질문을 던지고,
물체 상자는 YOLO11s·색 분할 결과와 IoU로 비교한다.

python3 vlm_bench.py frame.png --base-url http://localhost:11434/v1 \
    --models qwen3.5:4b qwen3.5:9b --repeat 5 --extra '{"reasoning_effort": "none"}'
"""
import argparse
import json
import os
import statistics
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src', 'vlm_scene'))
from vlm_scene.vlm_client import (  # noqa: E402, I202
    ask, boxes_to_pixels, build_request, DETECT_PROMPT, encode_image, parse_json)

# 정답을 아는 질문: (이름, 질문, 정답으로 인정할 단어들)
QUESTIONS = [
    ('count', 'How many cubes are on the ground? Answer with a number only.', ['3', 'three']),
    ('leftmost', "From the camera's view, what color is the leftmost cube? Answer one word.",
     ['blue']),
    ('closer', 'Which is closer to the camera, the person or the office chair? '
     'Answer one word.', ['chair']),
    ('sign_text', 'What text is written on the octagonal sign? '
     'If no text is visible, answer NONE.', ['none']),
    ('hydrant', 'What color is the fire hydrant? Answer one word.', ['red']),
]

# 기준 상자(픽셀 x1, y1, x2, y2): 사람·의자·소화전은 YOLO11s, 자동차는 YOLO11s 상자(클래스는 오답),
# 상자 3개는 30장 색 분할, 정지 표지판은 눈으로 잰 값(판+기둥)
REFERENCE = {
    'person': (456, 38, 519, 248),
    'chair': (222, 133, 319, 274),
    'fire hydrant': (89, 158, 151, 287),
    'car': (326, 102, 519, 178),
    'stop sign': (116, 72, 161, 202),
    'blue cube': (174, 318, 250, 398),
    'green cube': (295, 298, 345, 361),
    'red cube': (389, 317, 465, 397),
}
SYNONYMS = {'person': ['person', 'man', 'human', 'pedestrian', 'people'],
            'chair': ['chair'], 'fire hydrant': ['hydrant'],
            'car': ['car', 'vehicle', 'hatchback', 'van', 'suv'],
            'stop sign': ['sign']}


def iou(a, b):
    """두 상자 (x1, y1, x2, y2)의 IoU."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def ref_key(label):
    """모델이 붙인 이름을 기준 상자 이름으로 맞춘다. 상자는 색까지 맞아야 한다."""
    s = label.lower()
    if any(w in s for w in ('cube', 'box', 'block')):
        for c in ('blue', 'green', 'red'):
            if c in s:
                return f'{c} cube'
        return 'cube'  # 색이 없으면 상자 셋 중 가장 많이 겹치는 것으로 본다
    for k, words in SYNONYMS.items():
        if any(w in s for w in words):
            return k
    return None


def score_detect(objects, width, height):
    """기준 물체 8개 중 IoU 0.5 이상으로 찾은 개수, 평균 IoU, 기준에 없는 물체 수."""
    best = {k: 0.0 for k in REFERENCE}
    extra = 0
    for label, cx, cy, w, h in boxes_to_pixels(objects, width, height):
        k = ref_key(label)
        box = (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
        if k is None:
            extra += 1
            continue
        if k == 'cube':
            k = max((c for c in REFERENCE if c.endswith('cube')),
                    key=lambda c: iou(box, REFERENCE[c]))
        best[k] = max(best[k], iou(box, REFERENCE[k]))
    found = [v for v in best.values() if v >= 0.5]
    return len(found), (sum(found) / len(found) if found else 0.0), extra, best


def main():
    """모델마다 질문 5개와 물체 상자 찾기를 repeat번 반복한다."""
    p = argparse.ArgumentParser()
    p.add_argument('image')
    p.add_argument('--base-url', default='http://localhost:11434/v1')
    p.add_argument('--models', nargs='+', default=['qwen3.5:4b'])
    p.add_argument('--repeat', type=int, default=5)
    p.add_argument('--api-key-env', default='', help='API 키가 든 환경 변수 이름')
    p.add_argument('--extra', default='{}', help='요청 본문에 더할 JSON')
    p.add_argument('--fresh', action='store_true',
                   help='매번 픽셀 하나를 바꿔 서버의 이미지 캐시를 쓰지 못하게 한다')
    p.add_argument('--out', default='')
    a = p.parse_args()
    bgr = cv2.imread(a.image)
    h, w = bgr.shape[:2]
    url = encode_image(bgr)
    calls = [0]

    def image_url():
        """--fresh면 호출마다 다른 영상(실제 카메라처럼)을, 아니면 같은 영상을 보낸다."""
        if not a.fresh:
            return url
        calls[0] += 1
        img = bgr.copy()
        img[0:2, 0:2] = (calls[0] * 37) % 256
        return encode_image(img)
    key = os.environ.get(a.api_key_env) if a.api_key_env else None
    extra = json.loads(a.extra)
    report = {}
    for model in a.models:
        # 첫 호출은 모델을 GPU에 올리는 시간이 섞이므로 따로 잰다
        _, _, cold = ask(a.base_url, build_request(model, 'Say OK.', url, max_tokens=8,
                                                   extra=extra), key, timeout=600)
        r = {'cold_s': round(cold, 2), 'questions': {}, 'detect': []}
        for name, q, accept in QUESTIONS:
            rows = []
            for _ in range(a.repeat):
                body = build_request(model, q, image_url(), max_tokens=64, extra=extra)
                text, usage, dt = ask(a.base_url, body, key)
                ok = any(x in text.lower() for x in accept)
                rows.append({'answer': text[:60], 'ok': ok, 's': round(dt, 3),
                             'in_tok': usage.get('prompt_tokens'),
                             'out_tok': usage.get('completion_tokens')})
            r['questions'][name] = rows
            print(model, name, sum(x['ok'] for x in rows), '/', a.repeat,
                  'median', statistics.median(x['s'] for x in rows), 's',
                  '|', rows[0]['answer'], flush=True)
        for _ in range(a.repeat):
            body = build_request(model, DETECT_PROMPT, image_url(), max_tokens=1024, extra=extra)
            text, usage, dt = ask(a.base_url, body, key)
            try:
                objs = parse_json(text)
            except ValueError:
                objs = []
            if isinstance(objs, dict):  # {"objects": [...]}와 [...] 둘 다 받는다
                objs = objs.get('objects', [])
            n, mean_iou, n_extra, best = score_detect(objs, w, h)
            r['detect'].append({'found': n, 'mean_iou': round(mean_iou, 3), 'extra': n_extra,
                                'n_objects': len(objs), 's': round(dt, 3),
                                'out_tok': usage.get('completion_tokens'),
                                'best': {k: round(v, 2) for k, v in best.items()},
                                'raw': text[:1500]})
            print(model, 'detect', n, '/ 8', 'iou', round(mean_iou, 3), 'extra', n_extra,
                  round(dt, 2), 's', flush=True)
        report[model] = r
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump(report, f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
