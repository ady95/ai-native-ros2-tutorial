"""
37장: LLM에게 보여 줄 도구 스키마와, 실행 전에 인자를 검사하는 함수 (ROS 없이 돈다).

스키마는 OpenAI 호환 chat/completions의 tools 형식이다. Ollama와 공개 API가 같은 형식을 받는다.
"""
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
POSES = {
    'home': [0.0, -1.57, 0.0, -1.57, 0.0, 0.0],
    'pick_above': [0.0, -1.2, 1.5, -1.87, -1.57, 0.0],
    'place_above': [1.2, -1.2, 1.5, -1.87, -1.57, 0.0],
}
# 예제용 작업 안전 범위(rad). UR5e 사양이 아니라 이 실습 장면에서 허용하는 범위다
SAFE_RANGE = {
    'shoulder_pan_joint': (-3.0, 3.0), 'shoulder_lift_joint': (-2.5, -0.5),
    'elbow_joint': (-2.6, 2.6), 'wrist_1_joint': (-3.0, 0.0),
    'wrist_2_joint': (-3.0, 3.0), 'wrist_3_joint': (-3.0, 3.0),
}
MAX_SPEED = 1.0          # rad/s. 관절 하나가 이보다 빨리 움직이는 명령은 거부 (35-4)
DURATION = (1.0, 10.0)   # s


def _fn(name, description, properties=None, required=()):
    return {'type': 'function', 'function': {
        'name': name, 'description': description,
        'parameters': {'type': 'object', 'properties': properties or {},
                       'required': list(required)}}}


TOOLS = [
    _fn('get_robot_state',
        'Read the current UR5e joint positions (rad) and whether the arm is moving.'),
    _fn('list_controllers', 'List ros2_control controllers and their states.'),
    _fn('move_joint',
        'Move ONE joint to an absolute position. Other joints keep their current positions. '
        f'Joint speed must stay under {MAX_SPEED} rad/s, so choose duration_s accordingly.',
        {'joint': {'type': 'string', 'enum': JOINTS},
         'position_rad': {'type': 'number', 'description': 'target angle in radians'},
         'duration_s': {'type': 'number', 'minimum': DURATION[0], 'maximum': DURATION[1]}},
        required=('joint', 'position_rad', 'duration_s')),
    # 37-2: 상대 이동을 절대값 도구로 시키면 현재값을 안 읽고 보내는 모델이 있어 따로 만든 도구
    _fn('move_joint_by',
        'Rotate ONE joint by a relative amount from where it is now (e.g. "0.3 rad more").',
        {'joint': {'type': 'string', 'enum': JOINTS},
         'delta_rad': {'type': 'number', 'description': 'change in radians, + or -'},
         'duration_s': {'type': 'number', 'minimum': DURATION[0], 'maximum': DURATION[1]}},
        required=('joint', 'delta_rad', 'duration_s')),
    _fn('move_to_pose', 'Move the whole arm to a named pose.',
        {'name': {'type': 'string', 'enum': list(POSES)},
         'duration_s': {'type': 'number', 'minimum': DURATION[0], 'maximum': DURATION[1]}},
        required=('name', 'duration_s')),
    _fn('stop_motion', 'Cancel the current motion immediately.'),
]
WRITE_TOOLS = ('move_joint', 'move_joint_by', 'move_to_pose')


def motion_error(joint, target, duration_s, current=None):
    """관절 하나를 target(rad)까지 duration_s초에 움직여도 되는지 본다. 괜찮으면 None."""
    lo, hi = SAFE_RANGE[joint]
    if not lo <= target <= hi:
        return (f'{joint} target {target:.3f} rad is outside the safe range [{lo}, {hi}]. '
                'Do not retry with the same value; tell the operator.')
    if current is not None:
        need = abs(target - current[joint]) / MAX_SPEED
        if duration_s < need:
            return f'too fast: duration_s must be at least {need:.1f} s for this move'
    return None


def validate(name, args, current=None):
    """인자를 검사한다. (True, 정리된 인자) 또는 (False, LLM에게 돌려줄 오류 문장)."""
    spec = {t['function']['name']: t['function']['parameters'] for t in TOOLS}.get(name)
    if spec is None:
        return False, f'unknown tool {name!r}. Available: {[t["function"]["name"] for t in TOOLS]}'
    if not isinstance(args, dict):
        return False, 'arguments must be a JSON object'
    missing = [k for k in spec['required'] if k not in args]
    if missing:
        return False, f'missing arguments: {missing}'
    out = {}
    for key, rule in spec['properties'].items():
        if key not in args:
            continue
        v = args[key]
        if rule['type'] == 'number':
            try:
                v = float(v)
            except (TypeError, ValueError):
                return False, f'{key} must be a number, got {v!r}'
            if not rule.get('minimum', -1e9) <= v <= rule.get('maximum', 1e9):
                return False, f'{key}={v} out of range [{rule["minimum"]}, {rule["maximum"]}]'
        if 'enum' in rule and v not in rule['enum']:
            return False, f'{key}={v!r} is not one of {rule["enum"]}'
        out[key] = v
    if name == 'move_joint_by':                     # 상대값 → 절대값으로 바꿔 같은 검사를 받는다
        if current is None:
            return False, 'joint state not available yet'
        out['position_rad'] = current[out['joint']] + out['delta_rad']
    if name in ('move_joint', 'move_joint_by'):
        err = motion_error(out['joint'], out['position_rad'], out['duration_s'], current)
        if err:
            return False, err
    if name == 'move_to_pose' and current is not None:
        need = max(abs(q - current[j]) for j, q in zip(JOINTS, POSES[out['name']])) / MAX_SPEED
        if out['duration_s'] < need:
            return False, f'too fast: duration_s must be at least {need:.1f} s for this move'
    return True, out
