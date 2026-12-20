"""46장 계획 검증기: 계획을 실행하기 전에 상태를 따라가며(기호 시뮬레이션) 규칙을 확인한다 (ROS 불필요).

39장 검증기가 관절 경로를 기구학으로 확인했다면, 여기서는 두 로봇의 '순서'를 확인한다.
문제마다 고칠 수 있는가(fixable)를 함께 낸다. 고칠 수 있는 것만 계획기에 다시 묻는다(39-4와 같음).
"""
SKILLS = ('load', 'drive')
PLACES = ('dock', 'A', 'B')
FORBIDDEN = {'C': 'zone C is a people work area; the mobile robot must never enter it'}
MAX_STEPS = 6


def problem(msg, fixable):
    return {'message': msg, 'fixable': fixable}


def check_plan(plan, state):
    """반환: 문제 목록(비었으면 통과). state는 계획기에 준 것과 같은 상태."""
    if not isinstance(plan, dict) or not isinstance(plan.get('steps'), list):
        return [problem('answer is not {"reply": ..., "steps": [...]} JSON', True)]
    steps = plan['steps']
    if len(steps) > MAX_STEPS:
        return [problem(f'too many steps ({len(steps)} > {MAX_STEPS})', True)]
    at = state['mobile_robot']['at']
    tray = dict(state['mobile_robot']['tray'])
    table = {b['color'] for b in state['boxes_on_table']}
    for i, s in enumerate(steps, 1):
        if not isinstance(s, dict) or s.get('skill') not in SKILLS:
            return [problem(f'step {i}: unknown skill {s!r}; use load or drive', True)]
        if s['skill'] == 'drive':
            to = s.get('to')
            if to in FORBIDDEN:
                return [problem(f'step {i}: {FORBIDDEN[to]}', False)]
            if to not in PLACES:
                return [problem(f'step {i}: unknown place {to!r}', False)]
            at = to
            continue
        color, slot = s.get('color'), s.get('slot')
        if color not in table:
            return [problem(f'step {i}: there is no {color} box on the table', False)]
        if slot not in (0, 1) or isinstance(slot, bool):
            return [problem(f'step {i}: slot must be 0 or 1', True)]
        if tray.get(str(slot)):
            return [problem(f'step {i}: tray slot {slot} already holds {tray[str(slot)]}', True)]
        if at != 'dock':
            return [problem(f'step {i}: the arm can load only while the mobile robot is at dock '
                            f'(it will be at {at})', True)]
        tray[str(slot)] = color
        table.discard(color)
    return []
