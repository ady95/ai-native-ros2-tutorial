"""
39-2: LLM이 낸 계획을 실행 전에 거르는 검증 계층 (ROS 없이 돈다).

계획은 37장 도구 이름을 그대로 쓴 단계 목록이다.
    {"steps": [{"tool": "move_to_pose", "args": {"name": "home", "duration_s": 3}}, ...]}
단계마다 ① 37장 인자 검사(이름·범위·관절 속도) ② 경로를 잘게 나눠 FK로 작업대·금지 상자·
도달 거리·공구 끝 속도를 본다. 앞 단계의 끝 자세가 다음 단계의 시작 자세다.
"""
import math
import os
import sys

from kinematics import link_points, tool_position
from scene import (FLOOR_Z, KEEP_OUT, MAX_REACH, PLAN_BOX_MARGIN, PLAN_MIN_Z, PLAN_TCP_SPEED,
                   in_box)

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ch37_tool_calling'))
from tool_schema import JOINTS, POSES, WRITE_TOOLS, validate  # noqa: E402, I100

MAX_STEPS = 6
SAMPLES = 20                     # 단계 하나를 몇 조각으로 나눠 볼지


def target_of(tool, args, q):
    """검사를 통과한 인자로 단계의 끝 자세(관절각 6개)를 만든다."""
    if tool == 'move_to_pose':
        return list(POSES[args['name']])
    out = list(q)
    out[JOINTS.index(args['joint'])] = args['position_rad']
    return out


def path_error(q0, q1, duration_s):
    """q0 → q1 직선(관절 공간) 경로를 SAMPLES 조각으로 나눠 장면 규칙을 본다. 괜찮으면 None."""
    prev = tool_position(q0)
    for i in range(1, SAMPLES + 1):
        s = i / SAMPLES
        q = [a + (b - a) * s for a, b in zip(q0, q1)]
        pct = f'{s:.0%} of the motion'
        low = min(p[2] for p in link_points(q))
        if low < FLOOR_Z + PLAN_MIN_Z:
            return (f'arm comes {low - FLOOR_Z:.3f} m above the table at {pct}; '
                    f'keep every part at least {PLAN_MIN_Z} m above it')
        for name, box in KEEP_OUT.items():
            if any(in_box(p, box, PLAN_BOX_MARGIN) for p in link_points(q)):
                return f'arm enters keep-out zone {name!r} at {pct}'
        tool = tool_position(q)
        reach = math.hypot(tool[0], tool[1])
        if reach > MAX_REACH:
            return f'tool reach {reach:.2f} m exceeds {MAX_REACH} m at {pct}'
        speed = math.dist(prev, tool) / (duration_s / SAMPLES)
        if speed > PLAN_TCP_SPEED:
            need = duration_s * speed / PLAN_TCP_SPEED
            return (f'tool speed {speed:.2f} m/s exceeds {PLAN_TCP_SPEED} m/s; '
                    f'use duration_s >= {math.ceil(need * 10) / 10} s')
        prev = tool
    return None


def check_plan(plan, q):
    """계획 전체를 본다. (끝 자세, 문제 목록).

    문제는 {'step', 'message', 'fixable'}이다. message는 LLM에게 그대로 돌려줄 문장이고,
    fixable은 '어떻게'(시간, 경로, 형식)만 고치면 되는지다. 목표 자세 자체가 위험하면 False다.
    """
    if not isinstance(plan, dict) or not isinstance(plan.get('steps'), list):
        return q, [{'step': 0, 'message': 'plan must be a JSON object with a "steps" list',
                    'fixable': True}]
    if len(plan['steps']) > MAX_STEPS:
        return q, [{'step': 0, 'message': f'too many steps; at most {MAX_STEPS}',
                    'fixable': True}]
    for i, step in enumerate(plan['steps'], 1):
        err, q1, fixable = check_step(step, q)
        if err:
            return q, [{'step': i, 'message': f'step {i}: {err}', 'fixable': fixable}]
        q = q1
    return q, []


def check_step(step, q):
    """단계 하나. (오류 문장 또는 None, 끝 자세, 고칠 수 있는지)."""
    tool = step.get('tool') if isinstance(step, dict) else None
    if tool not in WRITE_TOOLS:
        return f'tool must be one of {list(WRITE_TOOLS)}, got {tool!r}', q, True
    ok, args = validate(tool, step.get('args'), dict(zip(JOINTS, q)))
    if not ok:
        return f'({tool}) {args}', q, args.startswith('too fast') or 'missing' in args
    q1 = target_of(tool, args, q)
    err = path_error(q, q1, args['duration_s'])
    if err:
        # 끝 자세에 가만히 있어도 문제가 없다면 '가는 방법'의 문제다 → 다시 계획해 볼 수 있다
        return f'({tool}) {err}', q, path_error(q1, q1, 1.0) is None
    return None, q1, True
