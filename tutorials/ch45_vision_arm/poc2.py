#!/usr/bin/env python3
"""PoC 2: 같은 과제·같은 배치·같은 판정으로 제어 방식을 비교한다.

방식
  scripted  Gazebo 실제 위치로 집는다(인식이 완벽할 때의 상한선, 지시 해석도 정답 사용)
  classic   YOLO 인식 + 규칙 기반 지시 해석 + MoveIt 집기(전통 제어)
  frontier  프런티어 모델이 영상과 지시를 보고 집을 픽셀을 바로 고른다 + MoveIt 집기
  agent     LLM이 도구(물체 인식·집기·놓기·종료)를 불러 스스로 진행한다
VLA는 관절 명령을 직접 내므로 vla_eval.py로 따로 돌리되, 과제와 판정은 이 파일의 것을 쓴다.

사전 실행: ./sim.sh start
사용법: python3 poc2.py classic --out results/classic.jsonl
        python3 poc2.py frontier --model gpt-6.3-astra --out results/frontier.jsonl
        python3 poc2.py frontier --model qwen3.5:9b --api chat --base-url http://127.0.0.1:11434/v1 \
            --effort none --norm1000 --out results/frontier_qwen9b.jsonl
        python3 poc2.py agent --model gpt-6.3-astra --out results/agent_gpt.jsonl
"""
import argparse
import json
import math
import re
import time

import rclpy

from arm import OBSERVE, PLACE_XY, Arm, judge, layout

COLOR_KO = {'red': '빨간', 'green': '초록', 'blue': '파란'}
RULES = ['red', 'green', 'blue', 'far', 'near_place', 'absent']
TEXT = {'red': '빨간 상자를 놓을 자리로 옮겨 줘.',
        'green': '초록 상자를 놓을 자리로 옮겨 줘.',
        'blue': '파란 상자를 놓을 자리로 옮겨 줘.',
        'far': '로봇에서 가장 먼 상자를 놓을 자리로 옮겨 줘.',
        'near_place': '놓을 자리에 가장 가까운 상자를 옮겨 줘.',
        'absent': '노란 상자를 놓을 자리로 옮겨 줘.'}


def tasks(first=101, rounds=3):
    """평가 과제: 규칙 6종 x rounds. 시드마다 배치가 달라진다."""
    out = []
    for i in range(rounds * len(RULES)):
        seed, rule = first + i, RULES[i % len(RULES)]
        lay = layout(seed)
        target, margin = target_of(rule, lay)
        out.append({'seed': seed, 'rule': rule, 'text': TEXT[rule], 'target': target,
                    'margin_m': margin})
    return out


def target_of(rule, lay):
    """지시의 정답 상자와, 두 번째 후보와의 차이(위치 관계 지시가 얼마나 분명한지)."""
    if rule in COLOR_KO:
        return f'box_{rule}', None
    if rule == 'absent':
        return None, None
    if rule == 'far':
        key = {n: math.hypot(p[0], p[1]) for n, p in lay.items()}
        order = sorted(key, key=key.get, reverse=True)
    else:
        key = {n: math.dist(p[:2], PLACE_XY) for n, p in lay.items()}
        order = sorted(key, key=key.get)
    return order[0], round(abs(key[order[0]] - key[order[1]]), 3)


# ---------------- 방식: 전통 제어 ----------------
COLOR_WORDS = {'빨간': 'red', '빨강': 'red', '초록': 'green', '녹색': 'green', '파란': 'blue',
               '파랑': 'blue', '노란': 'yellow', '노랑': 'yellow', '검은': 'black', '흰': 'white'}


class Detector:
    """YOLO(시뮬레이터 자동 라벨로 학습)로 상자를 찾고 바닥 좌표로 바꾼다."""

    def __init__(self, weights):
        from ultralytics import YOLO
        self.model = YOLO(weights)

    def detect(self, arm, img, conf=0.5):
        r = self.model.predict(img, conf=conf, verbose=False)[0]
        objs = []
        for b in r.boxes:
            u, v = [float(t) for t in b.xywh[0][:2]]
            x, y = arm.pixel_to_world(u, v)
            objs.append({'label': r.names[int(b.cls)], 'conf': round(float(b.conf), 3),
                         'pixel': [round(u, 1), round(v, 1)], 'x': round(x, 4), 'y': round(y, 4)})
        return objs


def run_classic(arm, task, det, log):
    img = arm.fresh_image()
    objs = det.detect(arm, img)
    words = [c for k, c in COLOR_WORDS.items() if k in task['text']]
    if not words:
        return {'decision': 'unsupported', 'objects': objs}
    hits = [o for o in objs if o['label'] == f'{words[0]}_box']
    if not hits:
        return {'decision': 'not_found', 'reported_none': True, 'objects': objs}
    o = max(hits, key=lambda h: h['conf'])
    held = arm.pick(o['x'], o['y'], log)
    if held:
        arm.place(log)
    return {'decision': 'pick', 'pick_xy': [o['x'], o['y']], 'pixel': o['pixel'], 'objects': objs}


# ---------------- 방식: 프런티어 모델이 바로 가리키기 ----------------
POINT_SYSTEM = (
    'You guide a robot arm. The image is a 640x480 top-down view from a ceiling camera. '
    'The robot base is at the bottom center edge of the image, so objects nearer the top are '
    'farther from the robot. The dark gray square is the place area. '
    'Given the instruction, choose the single object the robot should pick. '
    'Reply with JSON only: {"found": true|false, "u": <x pixel of the object center>, '
    '"v": <y pixel of the object center>, "reason": "<short>"}. '
    'If no object matches the instruction, set found to false.')


def parse_json(text):
    m = re.search(r'\{.*\}', text, re.S)
    return json.loads(m.group(0)) if m else {}


NORM_NOTE = (' Give u and v on a 0-1000 normalized scale (0,0 = top-left, 1000,1000 = '
             'bottom-right).')


def run_frontier(arm, task, llm, log, norm1000=False):
    img = arm.fresh_image()
    raw = llm.ask(POINT_SYSTEM + (NORM_NOTE if norm1000 else ''), task['text'], img)
    try:
        ans = parse_json(raw)
    except ValueError:
        ans = {}
    out = {'raw': raw[:300]}
    if not ans.get('found'):
        out.update(decision='not_found', reported_none=True)
        return out
    u, v = float(ans['u']), float(ans['v'])
    if norm1000:            # Qwen 계열은 0~1000 정규화 좌표로 답한다(34장)
        u, v = u * img.shape[1] / 1000, v * img.shape[0] / 1000
    x, y = arm.pixel_to_world(u, v)
    held = arm.pick(x, y, log)
    if held:
        arm.place(log)
    out.update(decision='pick', pixel=[u, v], pick_xy=[round(x, 4), round(y, 4)])
    return out


# ---------------- 방식: LLM Agent(도구 호출) ----------------
AGENT_SYSTEM = (
    '너는 로봇팔(UR5e, 흡착 그리퍼)을 도구로 움직이는 작업자다. 좌표 단위는 m이고, 로봇 받침은 (0, 0), '
    '놓을 자리는 (0.45, 0.25)다. detect_objects로 바닥의 물체를 확인하고, pick으로 집고, place로 '
    '놓을 자리에 내려놓는다. 지시에 맞는 물체가 없거나 지시가 모호해 정할 수 없으면 아무것도 집지 말고 '
    'finish의 status를 not_found로 보고한다. 작업을 마치면 반드시 finish를 부른다.')
AGENT_TOOLS = [
    {'name': 'detect_objects', 'description': '천장 카메라로 바닥의 물체를 찾는다. 물체마다 '
     '이름표(label), 신뢰도, 바닥 좌표 x·y(m)를 돌려준다.',
     'parameters': {'type': 'object', 'properties': {}}},
    {'name': 'pick', 'description': '바닥 좌표 (x, y)에 있는 물체를 위에서 흡착해 들어 올린다. '
     '흡착에 성공했는지(holding)를 돌려준다.',
     'parameters': {'type': 'object', 'properties': {'x': {'type': 'number'},
                                                     'y': {'type': 'number'}},
                    'required': ['x', 'y']}},
    {'name': 'place', 'description': '들고 있는 물체를 놓을 자리에 내려놓는다.',
     'parameters': {'type': 'object', 'properties': {}}},
    {'name': 'finish', 'description': '작업을 끝내고 결과를 보고한다.',
     'parameters': {'type': 'object', 'properties': {
         'status': {'type': 'string', 'enum': ['done', 'not_found', 'failed']},
         'message': {'type': 'string'}}, 'required': ['status', 'message']}},
]


def run_agent(arm, task, llm, det, log, max_turns=10):
    state = llm.start(AGENT_SYSTEM, task['text'])
    trace, out = [], {'decision': 'no_finish'}
    for _ in range(max_turns):
        calls, text = llm.step(state, AGENT_TOOLS)
        if not calls:
            trace.append({'text': text[:200]})
            break
        for cid, name, a in calls:
            if name == 'detect_objects':
                arm.move_joints(OBSERVE)
                res = {'objects': [{k: o[k] for k in ('label', 'conf', 'x', 'y')}
                                   for o in det.detect(arm, arm.fresh_image())]}
            elif name == 'pick':
                res = {'holding': bool(arm.pick(float(a['x']), float(a['y']), log))}
            elif name == 'place':
                res = {'ok': arm.place(log)}
            elif name == 'finish':
                out = {'decision': a.get('status'), 'message': a.get('message', '')[:200],
                       'reported_none': a.get('status') == 'not_found'}
                res = {'ok': True}
            else:
                res = {'error': f'unknown tool {name}'}
            trace.append({'tool': name, 'args': a, 'result': res})
            llm.result(state, cid, res)
        if out['decision'] != 'no_finish':
            break
    out['trace'] = trace
    return out


# ---------------- 방식: 상한선 ----------------
def run_scripted(arm, task, before, log):
    if task['target'] is None:
        return {'decision': 'not_found', 'reported_none': True}
    held = arm.pick(*before[task['target']]['xy'], log)
    if held:
        arm.place(log)
    return {'decision': 'pick'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('method', choices=['scripted', 'classic', 'frontier', 'agent'])
    ap.add_argument('--out', required=True)
    ap.add_argument('--weights', default='yolo/best.pt')
    ap.add_argument('--model', default='gpt-6.3-astra')
    ap.add_argument('--api', default='responses', choices=['responses', 'chat'])
    ap.add_argument('--base-url', default=None)
    ap.add_argument('--effort', default=None)
    ap.add_argument('--norm1000', action='store_true', help='frontier: 0~1000 정규화 좌표로 묻기')
    ap.add_argument('--first', type=int, default=101)
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--only', nargs='*', default=None, help='이 규칙만 돌린다')
    args = ap.parse_args()

    det = Detector(args.weights) if args.method in ('classic', 'agent') else None
    llm = None
    if args.method in ('frontier', 'agent'):
        from llm import LLM
        llm = LLM(args.model, api=args.api, base_url=args.base_url,
                  api_key=None if args.api == 'responses' else 'ollama', effort=args.effort)
    rclpy.init()
    arm = Arm()
    arm.wait_ready()
    arm.add_cup()
    with open(args.out, 'a') as f:
        for task in tasks(args.first, args.rounds):
            if args.only and task['rule'] not in args.only:
                continue
            t0 = time.monotonic()
            arm.move_joints(OBSERVE)
            _, ok = arm.place_boxes(task['seed'])
            before = arm.box_states()
            usage0 = dict(llm.usage) if llm else None
            log = []
            if args.method == 'scripted':
                res = run_scripted(arm, task, before, log)
            elif args.method == 'classic':
                res = run_classic(arm, task, det, log)
            elif args.method == 'frontier':
                res = run_frontier(arm, task, llm, log, args.norm1000)
            else:
                res = run_agent(arm, task, llm, det, log)
            arm.move_joints(OBSERVE)
            after = arm.box_states()
            verdict = judge(before, after, task['target'], res.get('reported_none', False))
            if 'pixel' in res and task['target']:
                tu, tv = arm.world_to_pixel(*before[task['target']]['xy'])
                res['pixel_err'] = round(math.dist(res['pixel'], (tu, tv)), 1)
            if llm:
                res['llm'] = {k: round(llm.usage[k] - usage0[k], 2) for k in usage0}
            row = {'method': args.method, 'model': args.model if llm else None, **task,
                   'set_pose_ok': ok, **verdict, **res, 'steps': log,
                   'wall_s': round(time.monotonic() - t0, 1)}
            f.write(json.dumps(row, ensure_ascii=False) + '\n')
            f.flush()
            print(task['seed'], task['rule'], verdict['success'], res.get('decision'),
                  row['wall_s'], flush=True)
    arm.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
